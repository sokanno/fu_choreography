# このプログラムはFragumentations of Unityというインスタレーションの駆動のためのメインのプログラムです。
# 30台程度の筒状のロボットが天吊りされ上下動に加え、ヨーの自由回転、並行をゼロとしてプラス・マイナス60度のピッチ回転が可能です。
# またリングLEDが4つ搭載されていて、前方の表裏、後方の表裏に取り付けられ、それぞれ独立に色を変化させることができます。
# いくつかのコレオグラフィが用意されており、MQTTでそれぞれのロボットに配信しています。

from vpython import *
scene.visible = False
scene.width = scene.height = 0

import math, random, struct, csv, time, json
from noise import pnoise2, pnoise1, pnoise3
import paho.mqtt.client as mqtt

import colorsys
import random
from math import radians, degrees, sin, cos

from osc_listener import start_osc_listener, params

from mqtt_listener import start, fetch_messages, stop
from pythonosc import udp_client
import struct
import threading
import queue

# ── 陣取りモード: territory/ のシミュレーション+音響クライアント ──
terr_color_smooth_s = 1.5   # 陣取りの色の追従の遅さ [s] (0.3 だとカオス中の色のちらつきが速すぎた。2026-09-24)
# 暗い筒(=天井にいる/疲れている)ほど彩度を抜いて白茶けたパステルにする (2026-09-28)。
# 彩度を抜いても最大成分は 1 のままなので明度(HSVのV)は変わらない。明度は下の dim で別に絞る。
terr_desat_dark = 0.0    # 彩度を抜く量 (0=抜かない, 1=真っ白)。★比較のため一時的に無効化。戻すなら 0.55
terr_dark_dim   = 1.0    # 暗い側の明度をさらに何倍するか (1.0=変更なし)。★一時的に無効化。戻すなら 0.80
# 陣取り: 高さ指令の速さ = ウィンチ上限 × これ。1.0 だと 1 フレームで差の 15% を詰めるため
# 実測で 26% の時間が上限 0.2 m/s を超え (ピーク 0.80 m/s)、実機が追いつけず遅れ続けていた
terr_z_speed_factor = 0.8
import os, sys
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "territory"))
try:
    from territory_test_sender import Territory as TerritoryModel, pitch_class as terr_pitch_class
    from territory_client import TerritoryClient
    TERRITORY_AVAILABLE = True
except Exception as _e:
    print(f"[territory] import失敗（陣取りモードは無効）: {_e}")
    TERRITORY_AVAILABLE = False

# 縮む部屋 (パントマイム): モデルと音響クライアントは press/ に (rain/territory と同じ流儀)
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "press"))
try:
    from press_model import PressModel, SQUEEZE_S as PRESS_SQUEEZE_S
    from press_client import PressClient
    PRESS_AVAILABLE = True
except Exception as _e:
    print(f"[press] import失敗（縮む部屋モードは無効）: {_e}")
    PRESS_AVAILABLE = False
# 潰し切る高さ [m]。z_anchor(2.0) 以下の人基準の高さなので全会場共通 (vz不要)
press_crush_z = 2.45  # 潰し高さ [m] (帯1.8〜3.1の中央。傾斜±12°が取れる 2026-11-13)
press_min_z   = 1.8   # 縮む部屋の床 [m] (全コレオ共通の床1.8 2026-11-12)
idle_cloud_min  = 0.05  # 待機モード: 雲の明るさ下限 (0%付近はLEDの段差が目立つので底上げ 2026-11-13)
idle_cloud_max  = 0.20  # 待機モード: 雲の明るさ上限 (純白で5〜20%。2026-11-13)
idle_cloud_scale = 0.08  # 待機モード: 雲の細かさ [1/m] (0.08 ≒ 差し渡し9〜12mの雲。小さいほど大きな塊で同期する)
idle_cloud_speed = 0.45  # 待機モード: 雲が流れる速さ [m/s]
idle_cloud_dir_deg = 35.0  # 待機モード: 雲が流れる向き [deg] (+x から反時計回り)
idle_dither     = True  # 待機モード: LED 8bit の段差を時間ディザでならす (暗い域は256段だと数段しかない)
presence_hold_s = 5.0   # 最後に人を見てからこれだけの間は「いる」扱い (フリッカ防止)
# 色: ストレス0=のんびり青 → 1=焦りの赤 (モデルのstressで補間)。
# 解放後は安堵の暖色、休息はさらに暗く。バウンス発光は白
press_col_calm  = (0.13, 0.30, 0.55)
press_col_alarm = (0.72, 0.10, 0.07)
press_base_warm = (0.43, 0.38, 0.29)
press_base_rest = (0.18, 0.19, 0.23)
# 普段の地色の明るさ (1=従来)。打たれた発光・潰しの白熱は従来の明るさまで上がるので、暗くするほど当たりが際立つ (IAMAS 2026-11-13)
press_base_dim  = 0.25
press_bri_attack_s  = 0.12  # 明るさが上がるときの追従時間 [s]
press_bri_release_s = 0.6   # 下がるときの追従時間 [s]

#=========================================================
# ここはどこか
place = "venue"  # "venue" or else  ※会場では "venue" に戻す (2026-08-18 自宅テストのためlocalhostへ)

# ロボット配置: "nmw" = New Media Week (25台, 1mライン5本, node_nmw.csv)
#              "fu"  = 従来の29台配置 (node.csv)
# ※ rain/ と territory/ の robots.json も同じ配置にすること (choreography/gen_robots_json.py で再生成)
layout = "iamas"
node_file = {"nmw": "node_nmw.csv", "fu": "node.csv", "iamas": "node_nmw.csv"}[layout]   # iamas: 配置未確定につき当面 nmw の25台を流用

# 会場の高さ (2026-09-09): 振付はコモネ(天高3.0m, 最高設定2.8m)基準で書かれている。
#   venue_top   … その会場でロボットが上がる最高高さ [m] (= maxZ)
#   z_anchor    … これ以下は「人基準の高さ」としてそのまま (向き合う 1.8–1.95, 鬼 1.8, 陣取り 1.9, The two of us 2.0 …)
#                 これより上は venue_top まで線形に引き伸ばして広いヘッドスペースを使い切る
#   cable_length_m … ケーブル長が分かれば設定 (None なら minZ=0.0 のまま)
VENUES = {
    # room = 部屋の床/天井サイズ (x, y) [m] (3D表示)。audience_area = 観客(シミュレーション/センサー)が動く範囲 (None なら従来どおりロボット配置の広さ)
    "fu":  dict(ceiling=3.0, top=2.8, cable_length_m=None, room=(6.4, 7.6), audience_area=None),   # コモネ
    "nmw": dict(ceiling=4.5, top=4.3, cable_length_m=3.0, room=(7.0, 6.0), audience_area=(7.0, 6.0)),   # New Media Week (吊元 4.5m, カーテンで奥行き(ライン方向x)7m × 横幅(観客から見た左右y)6m)。cable_length_m=3.0 → minZ=1.5: ファーム可動域2.8m(top 4.3基準)の下端。シミュも実機が届かない高さを命令しない
    "iamas": dict(ceiling=3.39, top=3.1, cable_length_m=3.0, room=(10.0, 14.0), audience_area=(10.0, 11.5)),   # IAMAS30 スイトピアギャラリー (2026-11-14〜)。天高3.5m−11cm=吊元3.39m, 最高は実測3.1m (2026-11-13ファーム調整後の実測)。配置キープランU-01: 右室内法2117×1399cm、FUは可動壁より東の幅約10mゾーンで、ユニット5本(各5m)は東西向き・間隔1m・東壁から245cm。南北は可動壁(長さ11.05m)の中点基準で北壁から352.5/452.5/552.5/652.5/752.5cm (2026-10-29変更。旧=部屋センター500/400/500、キープランU-01は要改訂)。実際の作品は部屋センターより約1.5m北だが、原点=作品中心なので描画はそのままでOK。audience_area は南の菅実花エリアを除いた概算仮置き
}
venue = VENUES[layout]
design_top = 2.8   # 振付の設計基準 (コモネの最高高さ)。変更しないこと
z_anchor   = 2.0
z_scale    = (venue["top"] - z_anchor) / (design_top - z_anchor)   # fu: 1.0, nmw: 2.875

def vz(h):
    """コモネ基準の高さ [m] → この会場の高さ [m]。z_anchor 以下はそのまま、上は venue_top まで引き伸ばす。"""
    return h if h <= z_anchor else z_anchor + (h - z_anchor) * z_scale

def vdz(d):
    """z_anchor より上で使う振幅・スパン [m] のスケール。"""
    return d * z_scale

# ロボットへ送る高さ(mm)のオフセット。ファームウェアは2.8m超の値で動きを制限する
# (=天井高2.8m固定の絶対高さ解釈、2026-09-27確認)ため、実寸高さから
# venue["top"] - design_top (nmw: 1.5) を引いて 0〜2.8 の範囲で送る。
# 実高 h に置くには v = h - offset (top 4.3→2.8, 下端 1.5→0)。動きは1:1のまま。
robot_z_offset_m = venue["top"] - design_top

# ウィンチの最大上下速度 [m/s] (2026-09-09 実測値 200 mm/s)。周期運動の振幅×角速度がこれを超えないように使う
winch_max_speed_mps = 0.2
#=========================================================

# SuperCollider サーバーのホストとポート
HOST = "127.0.0.1"
SC_PORT = 57120 # 57120 is SupperCollider, max uses 57121
MX_PORT = 57121 # 57120 is SupperCollider, max uses 57121
osc_client_sc = udp_client.SimpleUDPClient(HOST, SC_PORT)
osc_client_max = udp_client.SimpleUDPClient(HOST, MX_PORT)

# ─── モード切替トランジション用 ─────────────────────
is_transitioning   = False
transition_start   = 0.0
transition_duration = 2.0   # 切り替えを何秒かけるか

# ========================================================
# グローバルパラメータ（初期値）
# ========================================================
paused = False          # 一時停止フラグ


# ========================================================
# マニュアルモード用のグローバル変数
# ========================================================
manual_commands = {}  # {target_id: {"z": float, "yaw": float, ...}}
manual_global = {}    # 空の辞書で初期化（Noneではなく）


separationFactor = 0.14
cohesionFactor   = 1.76
rotationSpeed    = 0.001      # 3Dカメラの周回速度。0で視点固定。0.001 ≈ 1周5分 (2026-11-03 再開)
cameraAngle      = (-math.pi/2 - math.radians(26)) if layout == "iamas" else 0.0        # 固定視点の方位 (rad)。0 = 配置図の右側(PC側)から見る = gen_node_nmw.py の FRONT="right"。left→math.pi, bottom→-math.pi/2, top→math.pi/2。iamas: 図面の矢印どおり南南西から北北東へ斜めに見る (真南-26°, 2026-10-22)
# 会場の方位 (2026-09-28 実測)。ロボットのコンパスはキャリブレーション済みで、0 を送ると北を向く。
# シムの yaw は 0=手前(+x)・反時計回り、コンパスは 0=北・時計回りなので、送信時に反転して合わせる
# (send_robot_data)。会場が変わったらこの1つだけ測り直せばよい。
# Max へ送る位置の座標変換。Max/SC の音場は「+x=手前(スピーカー1・2側), +y=右(2・4側)」で作ってある (NMW の正面=+x)。
# IAMAS は正面 (観客側) が +y (ID 5/10/15/20/25 の列) なので、(x, y) → (y, -x) に回して送る。
# 会場スピーカー 1左前(ID5の角) 2右前(ID25) 3左奥(ID1) 4右奥(ID21) (2026-11-13 会場で確認)
def audio_xy(x, y):
    if layout == "iamas":
        return y, -x
    return x, y

venue_back_bearing_deg = 170.0   # 観客から見て「奥」の方位 [度]。NMW: 170 = 南
radius           = 7.0 if layout == "iamas" else 5.5   # 3Dカメラの作品中心からの距離 [m]。iamas: 少し引いた画角 (2026-10-22)
cameraHeight     = 2.45       # = press_crush_z (潰れる高さと同じ目線。元: 1.0)

noiseScale   = 0.01
noiseSpeed   = 0.01
waveScale    = 0.2
waveStrength = 0.1
flow_target_height = vz(2.5)

showPole = True

# LEDs は白一色
led_color = vector(1,1,1)

# 新規追加パラメータ（Appearance Control）
bg3d_brightness = 0.1   # 3D背景の明るさ (0=真っ黒, 1=真っ白)
bg2d_brightness = 0.1   # 2D背景の明るさ
led_amp         = 1.0   # LED 波の振幅スケーラ

# ========================================================
# 各シーンごとのdetect_radius
# ========================================================
detect_radius_mawaru = 0.0  # 回る天井モード用
detect_radius_tenge = 0.0  # 天上天下唯我独尊モード用
detect_radius_fish = 4.0  # 魚群モード用
detect_radius_shimmer = 0.0  # シマー用（未使用）


# ========================================================
# HSB カラー制御パラメータ（0.0～1.0）
# ========================================================
base_hue   = 0.2   # 虹の開始位置 (0=赤, 0.33=緑, 0.66=青, …)
hue_span   = 0.07   # 使う虹の幅 (1.0なら全域、0.5なら半分だけ)
hue_vari   = 0.1   # 波動による微揺らぎ（既存）
hue_speed  = 1.0   # 波動の速さ（既存）
waveScale  = 0.2   # 波の空間スケール（既存）
noise_time = 0.0   # 時間カウンタ（既存）
led_amp    = 1.0   # 波の振幅（既存）
base_sat   = 1.0   # ← 追加：彩度のデフォルト

# ========================================================
# 定数
# ========================================================
ROWS, COLS     = (7, 7) if layout == "fu" else (5, 5)   # 格子隣接(boids用)の行列数 (fu=29台7x7相当, それ以外=node_nmw.csv 25台5x5)
maxZ = venue["top"]                       # 会場の最高高さ (fu 2.8 / nmw 4.3)
minZ = max(0.0, venue["ceiling"] - venue["cable_length_m"]) if venue["cable_length_m"] else 0.0
sepDist        = 0.4
agent_length   = 0.30
agent_radius   = 0.075/2
cable_radius   = 0.01
led_radius     = agent_radius

# ========================================================
# 天上天下唯我独尊モード用パラメータ（グローバル初期値）
# ========================================================
# groupA_count     = 1                   # A グループの台数（残りは B）
sine_freq   = 0.1                 # 正弦波の周波数 [Hz]
sine_amp   = (maxZ - minZ) / 4   # 正弦波の振幅
color_speed      = 0.03                 # LED 色変化の速度

# スライダーから直接書き換える「目標値」
target_sine_amp  = sine_amp
target_sine_freq = sine_freq

# update_tenge 内で実際に使う「現在値」
current_sine_amp  = target_sine_amp
current_sine_freq = target_sine_freq

# ========================================================
# 回る天井モード用パラメータ
# ========================================================
# tilt_angle_deg   = 5.5    # 平面の傾き（°）
plane_rot_speed  = 0.3     # 回転速度（rad/s）
plane_angle      = 0.0     # フレームごとに増加

# ─── 自転ステップ回転用パラメータ（全員同期） ──────────────────
# 面の公転はそのまま。筒の自転(yaw)だけ全員揃ってカクカク動かす
step_yaw_interval_min = 3.0           # 待機時間の最小値（秒）
step_yaw_interval_max = 7.0           # 待機時間の最大値（秒）
step_yaw_angle_min    = 30.0          # 1ステップの回転角度の最小値（度）
step_yaw_angle_max    = 180.0         # 1ステップの回転角度の最大値（度）
step_yaw_speed_base   = 90.0          # 自転回転速度の基準値（度/秒）
step_yaw_speed_dps    = 90.0          # 自転回転速度（実行時にランダム決定）
ceiling_look_prob     = 0.5           # 人を検出中、ステップ回転のうちこの割合で全員がその人の方を向く (2026-11-13)

# グローバルステート（全筒共有）
step_yaw_state        = "waiting"     # "waiting" or "rotating"
step_yaw_next_time    = 0.0           # 次の回転開始時刻
step_yaw_delta        = 0.0           # 今回の回転量（度、符号付き）
# plane_height     = 2.5     # 平面中心の高さ

# Audience の人数設定（0～10）
audience_count = 2
audiences = []   # リストは後で埋める
# ─── グローバルにノイズ用パラメータを追加 ─────────────────
audience_noise_scale = 0.5    # 空間解像度（大きいほどゆっくり変化）
audience_noise_speed = 0.2    # 時間変化の速さ
audience_speed_amp = 0.5   # 0.0＝固定速度、1.0＝±50%の変動幅

# 人が近くにいたら優先で向く検出半径[m]
detect_radius = 2.5

# ─── ② 鬼さんこちらモード用グローバルパラメータ ────────────────────────
oni_empty_radius     = 2.5    # 空き半径（スライダーで可変）
oni_min_select_dist  = 2.5    # 降下候補最小距離
oni_max_select_dist  = 4.0    # 降下候補最大距離
oni_descent_speed    = 0.2    # 降下速度[m/s]
oni_return_speed     = 1.0    # 緊急上昇速度[m/s]
oni_target_z         = vz(1.8) # 降下目標Z[m] (人基準、会場で変えない)

# ステートマシン用
oni_state            = "idle" # "idle","descending","waiting","ascending"
oni_next_time        = 0.0    # 次の降下開始時間
oni_current_idx      = None   # 選択中のAgentインデックス
oni_target_aud       = None   # 選択中のAudience
oni_wait_start       = 0.0    # 停止開始時刻

# ─── グローバル変数 ─────────────────────────────────────
oni_color_start     = 0.0            # 降下開始時刻（色イージング用）
oni_initial_color   = vector(1,1,1)  # 降下開始時の色
oni_target_color    = vector(1,1,1)  # 2 秒後に向かう反対色

# --------------------------------------------------------
# Audience 表示モード
#   False … ランダム歩行（既存）
#   True  … MQTT “ca” 座標で直接配置（センサーモード）
# --------------------------------------------------------
sensor_mode         = True         # ← 変更なし
sensor_people: list['Audience'] = []   # ★ New: 複数人用リスト
last_aud_msg_time   = -999.0
PRESENCE_TIMEOUT    = 1.0           # 秒：信号が途絶えてから非表示まで


# ─── Sound‑reaction globals ──────────────────────────────────
last_sound_coords   = None     # (x, y) in m
last_sound_time     = -1.0     # sim_time at reception
SOUND_REACT_TIME    = 1.0   # 振り向きが効いているピーク時間
SOUND_REACT_DECAY   = 1.0   # フェードアウト
SOUND_TURN_TIME     = 0.5   # ← ★ 完全に振り向くまでに使える時間

# ==== Fish‑school mode params ====
fish_align_factor  = 0.5    # 向きそろえ強度
# 群全体の平均高さのゆらぎ (2026-09-09, NMW): 基準高さの上に 0〜fish_school_drift_range [m] を Perlin ノイズで上乗せ
# → 群の動く範囲が上方向に +1m 広がり、平均高さがゆっくり上下する。コモネは 0 で従来どおり
fish_school_drift_range = 0.0 if layout == "fu" else (0.4 if layout == "iamas" else 1.0)   # [m] (IAMAS: 帯1.2〜2.4=コモネ帯+下40cmに収める)
fish_base_no_person_nmw = 2.5   # NMW の魚群の基準高さ [m] (人検出なし。帯 = 基準-0.4 〜 基準+1.0+0.4 = 2.1〜3.9m)
# 天上天下: 位相速度 [rad/s] (すれ違い間隔 = π/速度)。NMW は振幅が大きいので遅め (2026-09-09)
# 回る天井: 夕焼けで赤くなる側。+1 = +x 端 (コモネ従来)、-1 = -x 端 (NMW では観客から見て奥、2026-09-09)
sunset_x_sign = 1.0 if layout == "fu" else -1.0
# 夕焼け側の向き (平面図で、上の x 端から反時計回りに何度回すか)。IAMAS: -x 端から反時計回り90° = -y 端 (2026-11-13)
sunset_rot_deg = 90.0 if layout == "iamas" else 0.0
# 回る天井: 空の色彩サイクル(夜→朝→昼→夕→夜)の1日の長さ [s] (2026-09-28: 120→150)
ceiling_day_length_s = 150.0
# 回る天井: 面の回転速度の倍率。NMW は高低差が vdz で約2.9倍になり各筒の上下が速く見えるので半分に (2026-09-09)
plane_rot_speed_scale = 1.0 if layout == "fu" else (0.67 if layout == "iamas" else 0.5)   # 高低差が vdz 倍(iamas 1.5 / nmw 2.9)になる分、回転を落とす
# 回る天井: True なら面が上限 maxZ を超える分だけ面全体を下げ、上側が平らに並ぶのを避ける (コモネは高さ制限ゆえ従来どおりクリップ)
plane_keep_below_top = (layout != "fu")
plane_spread_amp = 0.0   # 回る天井の面の高低差の半分 [m] (毎フレーム更新、角速度の制限に使う)
plane_min_z = minZ if layout == "fu" else (1.8 if layout == "iamas" else 2.0)   # 下限 [m] (IAMAS: 全コレオ共通の床1.8 2026-11-12)
tenge_speed_init  = 0.7 if layout == "fu" else 0.4          # 初期値 (fu 4.5 s / 他 7.9 s 間隔)
# 天上天下: 孤立に戸惑って他の筒を見回す動き (2026-09-29)。Group B の一部だけに付ける。
# 一定時間ごとに「見る相手」を選び直し、その相手へヨーとピッチを向ける。
# 相手が自分より高ければ見上げ、低ければ見下ろす形になる。すれ違いのたびに誰が戸惑うか引き直す
tenge_confused_ratio    = 0.5         # Group B のうち戸惑う割合 (0=なし, 1=全員)
tenge_confused_gaze_s   = (0.5, 1.4)  # 一人を見ている時間 [s] の範囲 (2026-09-29: 1.2-3.0 から短く)
tenge_confused_leader_p = 0.35        # 見る相手がリーダー(A)になる確率。A は高さが違うので見上げ/見下ろしになる
tenge_confused_yaw_dps  = 150.0       # 首を横に振る速さ [度/秒] (回る天井は 45-180 で回しているので余裕内)
tenge_confused_pitch_dps = 70.0       # 見上げ/見下ろしの速さ [度/秒] (横より落ち着かせる)
tenge_speed_range = (0.5, 0.8) if layout == "fu" else (0.3, 0.5)   # すれ違いごとの再抽選範囲
fish_base_no_person = vz(2.0) if layout == "fu" else (2.2 if layout == "iamas" else fish_base_no_person_nmw)   # 人がいない時の基準高さ (IAMAS: 帯1.8〜3.0、床1.8)
# 魚群: はぐれ個体 (2026-11-03) — 時折1匹が群れを離れ、ポツポツと合流する奴が増え、
# やがて強い波が来て全体の動きに飲み込まれて戻る
fish_stray_enabled   = False         # 2026-11-13「なしにしましょう」で無効化 (仕組みは残置)
fish_stray_interval  = (25.0, 50.0)  # はぐれ発生の間隔 [s]
fish_stray_offset_m  = 1.1           # 群れからの離れ幅 [m] (空いている側へ)
fish_stray_recruit_s = (4.0, 9.0)    # 合流チェックの間隔 [s]
fish_stray_recruit_p = 0.6           # そのとき1匹が合流する確率
fish_stray_max_n     = 6             # はぐれ組の最大匹数
fish_stray_dur       = (18.0, 32.0)  # はぐれ継続時間 [s] (この後、強い波が来る)
fish_wave_surge_s    = 7.0           # 飲み込む波の長さ [s]
fish_wave_surge_amp  = 2.5           # その間の波の振幅倍率
fish_stray_mix_tau   = 6.0           # 離脱/帰還のなめらかさ [s] (1.1m/6s=0.18m/s でウィンチ内)
fish_drift_offset = 37.0   # ゆらぎノイズの時間オフセット (モード開始時に「高いところ」から始まるよう選び直す)
fish_school_drift_speed = 0.04                              # ノイズの時間スケール (小さいほどゆっくり、0.04 ≈ 20–30 s 周期)
fish_sep_dist      = 0.35   # 距離しきい値
fish_coh_factor    = 1.2    # 群れへの吸引
fin_osc_amp_deg    = 4.0    # 尾びれ振幅 (deg)
fin_osc_freq_hz    = 1.5    # 尾びれ周波数

# ==== Shimmer mode params ====
shim_base_freq_hz = 10.0      # 垂直バイブ＝ 10 Hz（以前 5 Hz）
shim_base_amp_m   = 0.01      # ±1 cm
shim_wave_speed   = 1.2       # m/s
shim_trigger_mean = 6.0       # 波トリガ平均間隔[s]
shim_front_tol    = 0.35      # 波前線の厚み[m]

# 水平回転キック
shim_kick_yaw_deg = 60.0      # ピーク ±90°
shim_kick_rise    = 0.5       # 0→MAX 0.5 s
shim_kick_decay   = 0.8       # その後指数減衰 τ

# Shimmer wave bookkeeping
next_shim_time = 0.0      # 次トリガー時刻
wave_fronts = []          # [(origin_i, origin_j, start_time)]
color_rise_time   = 0.5      # 色をグラデーションする秒数
wave_events = []


#   人が来なくなってから “何秒” で全員を隠すか
PRESENCE_TIMEOUT = 1.0        # ★ 1 秒
last_aud_msg_time = -999.0

# ========================================================
# 見えない蝶々モード用パラメータ
# ========================================================
# 蝶の移動パラメータ
# 蝶の移動パラメータ
butterfly_speed = 0.6                # ★トップスピードを半分に（0.8→0.4）
butterfly_speed_min = 0.05           # ★最低速度（ほぼ止まる）
butterfly_speed_variation = 0.8      # ★速度変動の幅
butterfly_z_base = 1.0               # ★蝶の基準高さを1.0mに
butterfly_z_amplitude = 0.25         # ★振幅を小さく（0.5m〜1.5mの範囲に収める）
butterfly_flutter_freq = 2.0
butterfly_flutter_amp = 0.15         # ★ひらひらも控えめに
butterfly_path_noise_scale = 0.3
butterfly_path_noise_speed = 0.2

# 蝶の状態管理
butterfly_state = "flying"

# ★飛行時の筒の基準高さ
butterfly_base_z_flying = vz(2.3)    # flying時の基準高さ (IAMASでは蝶は未使用)

# 花に止まる時のパラメータ
butterfly_rest_interval_min = 20.0
butterfly_rest_interval_max = 30.0
butterfly_rest_duration_min = 5.0
butterfly_rest_duration_max = 10.0
butterfly_rest_z = 0.6               # ★花の高さ（蝶の飛行範囲より低く）

# 筒の振る舞いパラメータ
# 飛行中（repel: 距離を取る）
butterfly_z_influence_radius = 4.5
butterfly_z_influence_strength_flying = 0.5   # ★少し控えめに（基準が高いので）

# 休憩中（attract: 近づく - 逆円錐型）
butterfly_z_influence_strength_resting = 1.2
butterfly_funnel_radius = 5.0                 # 影響を受ける最大半径
butterfly_funnel_inner_radius = 1.0           # ★内側の半径（ここまでは最低点）
butterfly_funnel_min_z = vz(2.0)              # ★最低点（半径1m以内）- 休憩中
butterfly_funnel_max_z = vz(2.4)              # ★最高点（遠いところ）

# 色パラメータ
butterfly_color_near = vector(1.0, 0.4, 0.6)
butterfly_color_far = vector(1.0, 0.5, 0.2)
butterfly_color_distance_near = 1.0
butterfly_color_distance_far = 5.0
butterfly_brightness_near = 1.0
butterfly_brightness_far = 0.15

# 休憩中の特別な色
butterfly_color_resting_near = vector(1.0, 0.3, 0.5)
butterfly_color_resting_far = vector(0.9, 0.6, 0.3)

# ★蝶の可視化（デバッグ用）
butterfly_visible = False  # True: 赤点を表示, False: 非表示

detect_radius_butterfly = 0.0

# ========================================================
# The two of us モード用パラメータ
# ========================================================
# 降下: コモネは従来どおり一直線 0.8 m/s。NMW は空間が広いのでゆっくり降りながら上下に揺れる (2026-09-09)
# ウィンチ 0.2 m/s のスルー制限下で調整 (2026-09-09): NMW は 4.3→2.0 m を約 22 s、途中で合計 0.2 m ほど戻り上がる
twofus_descend_speed    = 0.8 if layout == "fu" else winch_max_speed_mps   # 降下速度 [m/s] (NMW: まっすぐ 0.2 m/s、2.3 m を約 12 s)
twofus_descend_bob_amp  = 0.0                                # 降下中の上下ゆらぎ振幅 [m] (0 で一直線。ユーザー判断 2026-09-09: 降下は揺らさない)
twofus_descend_bob_hz   = 0.12                               # ゆらぎの基本周波数 [Hz]
twofus_target_z         = vz(2.0) if layout == "fu" else (2.0 if layout == "iamas" else 2.5) # アクティブ筒の目標高さ [m] (IAMAS: 床1.8 2026-11-12)
twofus_bob_min          = vz(1.8) if layout == "fu" else (1.8 if layout == "iamas" else 2.3) # 上下動の下限 [m] (IAMAS: 全コレオ共通の床1.8)
twofus_bob_max          = 2.2 if layout == "fu" else (2.2 if layout == "iamas" else 2.7)     # 上下動の上限 [m] (帯の幅 0.4 m は保つ)
twofus_z_off_max        = 0.6 if layout == "iamas" else 0.0   # 降下高さの個体差 [m] (IAMAS: 基準1.4+0〜0.6 → 1.4〜2.0、2026-11-03)
twofus_mob_z            = maxZ   # モブの高さ（天井）
twofus_interaction_dur_min = 4.0   # 交信の最短時間 [s]
twofus_interaction_dur_max = 12.0  # 交信の最長時間 [s]
twofus_action_dur_min   = 1.5    # 1アクションの最短持続 [s]
twofus_action_dur_max   = 4.0    # 1アクションの最長持続 [s]
# 帰還速度: NMW はウィンチ上限 0.2 m/s の範囲で「名残惜しい〜怒っている」の差を残す
twofus_return_speed_min = 0.3 if layout == "fu" else 0.12   # 帰還速度の最小 [m/s]（名残惜しい。NMW 2.3 m を約 19 s）
twofus_return_speed_max = 2.0 if layout == "fu" else winch_max_speed_mps   # 帰還速度の最大 [m/s]（怒っている）
twofus_blink_fast_freq  = 6.0    # 速い点滅の周波数 [Hz]
twofus_blink_slow_freq  = 0.5    # 遅い点滅の周波数 [Hz]
twofus_farewell_dur     = 3.0    # 別れの演出時間 [s]
twofus_wait_gather      = False  # True: 全員が天井に揃ってから最初の2台が降りる / False: 待たずにすぐ降ろす (2026-09-24 ユーザー判断)
twofus_gather_timeout   = 30.0   # モード開始時に全員が天井に揃うのを待つ上限 [s] (0.2 m/s なら 2.3 m で約 12 s)
# 帰還の「戸惑い」: 確率で 1〜2 回、少し下がって(相手の方へ戻りかけて)から上り直す。残りはまっすぐ帰る (ミックス)
twofus_hesitate_prob    = 0.1    # 戸惑いながら帰る確率 (2026-09-24: 0.5→0.1 ほぼ素直に退散)
twofus_hesitate_dip_m   = (0.15, 0.35)   # 1 回の戻り下がり量 [m] の範囲
twofus_hesitate_pause_s = (0.8, 2.0)     # 下がった後に止まる時間 [s] の範囲

# 向き合う: 降りきってから GridEye(自律モード)を有効にする (2026-09-28)。
# 以前はシーンに入った瞬間に at=1 を立てていたので、まだ天井にいるうちから人を追い始めていた。
facing_z_range           = (1.7, 1.95) if layout == "iamas" else (2.2, 2.35) # 降下先の高さ [m] の範囲。
                                       # IAMAS: 向き合うだけ例外的に1.7まで (全コレオ床1.8の例外、2026-11-12)。
                                       # NMW: 現場で計40cm上げ 1.8-1.95→2.2-2.35。
                                       # 人基準の実寸。vz() は通さない (2.0 を超えると会場スケールで引き伸ばされるため。fu では vz は恒等)
facing_arrive_margin_m   = 0.05         # 目標にこれだけ近づいたら到着とみなす [m]
facing_descend_pitch_deg = 0.0          # 降下中のピッチ [度] (到着後は 90 = 自律制御の合図)
facing_descend_dim       = 0.0          # 降下中の明るさの倍率 (到着後=1.0)。0 = 消灯したまま降りてくる

def twofus_descend_step(ag, floor_z, t, dt):
    """降下1ステップ。名目の高さ ag.twofus_desc_nom を twofus_descend_speed で下げ、その上に
    正弦+Perlinノイズの上下ゆらぎ (twofus_descend_bob_amp) を重ねる。ゆらぎは降下の始点・終点で
    0 に絞る (0.4 m のランプ) ので floor_z には必ず着く。状態は降下以外の枝で None に戻すこと。"""
    if getattr(ag, "twofus_desc_nom", None) is None:
        ag.twofus_desc_nom = ag.z
        ag.twofus_desc_start = ag.z
        ag.twofus_desc_t0 = t
        ag.twofus_desc_off = random.uniform(0.0, 100.0)
    ag.twofus_desc_nom = max(floor_z, ag.twofus_desc_nom - twofus_descend_speed * dt)
    nom = ag.twofus_desc_nom
    ramp = 0.4
    env = min(1.0, (ag.twofus_desc_start - nom) / ramp) * min(1.0, (nom - floor_z) / ramp)
    env = max(0.0, env)
    tt = t - ag.twofus_desc_t0 + ag.twofus_desc_off
    bob = (math.sin(2 * math.pi * twofus_descend_bob_hz * tt) * 0.6
           + pnoise1(tt * 0.7 + ag.twofus_desc_off) * 0.8)
    return max(floor_z, min(maxZ, nom + twofus_descend_bob_amp * env * bob))

# ========================================================
# ホタルモード用パラメータ（グローバル）
# ========================================================
# 基本発光パラメータ
firefly_base_period = 4.0        # 基本発光周期[秒]
firefly_period_variance = 0.25   # 周期の個体差（±25%。2026-09-27「もう少しシンクしなくても」で 0.2→0.25）
firefly_flash_rise = 0.05        # 発光立ち上がり時間
firefly_flash_hold = 0.1         # 発光維持時間
firefly_flash_decay = 0.2        # 発光減衰時間

# 同期パラメータ（Kuramotoモデル）
firefly_coupling_strength = 0.35  # 結合強度 (2026-09-27「もう少しシンクしなくても」で 0.5→0.35)
firefly_coupling_radius = 2.5     # 影響を受ける半径[m] (2026-09-27: 3.0→2.5、より局所的なクラスタ化)
firefly_phase_shift = 0.25        # 光を見た時の位相シフト量
firefly_fov_angle = 120.0          # 視野角[度]（前方90°に変更）

# 群れと個の分離パラメータ
firefly_isolation_threshold = 3.5  # これ以上離れると孤立とみなす[m]

# 音の遅延キュー（光→音のタイミングずらし）
firefly_sound_delay = 0.1  # 秒
_firefly_sound_queue = []  # [(send_time, osc_args), ...]
firefly_isolation_drift = 0.02     # 孤立時の位相ドリフト速度

# ★ 向き制御パラメータ（新規）
firefly_sync_high_threshold = 0.9   # これ以上同期したら向きを変える
firefly_sync_low_threshold = 0.4    # これ以下に孤立したら向きを変える
firefly_turn_probability = 0.02     # 毎フレームの方向転換確率（条件満たした時）
firefly_turn_speed = 60.0           # 方向転換速度[度/秒]
firefly_turn_duration = 1.5         # 方向転換にかける時間[秒]
firefly_sync_memory = 0.95          # 同期率の移動平均係数（大きいほど滑らか）

# 高さ動作パラメータ
# 待機高さ: NMW では同期するほど下がってくる (色が青→緑になるほど低く、2026-09-09 ユーザー要望)。コモネは従来の固定 2.3
firefly_z_base_unsynced = vz(2.3) if layout == "fu" else (2.45 if layout == "iamas" else 3.9)   # 位相がずれている(青い)時の待機高さ [m] (IAMAS: コモネ相当)
firefly_z_base_synced   = vz(2.3) if layout == "fu" else (2.0 if layout == "iamas" else 2.5)   # 揃っている(緑の)時の待機高さ [m] (IAMAS: 振幅±0.2込みで最低1.8)
firefly_z_base_smooth   = 1.5     # 待機高さの追従時定数 [s] (スパン拡大に合わせ 0.5→1.5: 実効スルーを従来並みに)
firefly_z_base = firefly_z_base_unsynced   # トランジション先 (モード開始時の高さ)
# 高さの振幅: 上下は発光位相(周期 4 s ±20%)に同期するので、振幅/2 × 2π/3.2 s ≤ ウィンチ 0.2 m/s → 振幅 ≤ 0.20 m。
# vdz(0.15)=0.43 m は 0.34 m/s で超過していたため NMW は 0.20 に (2026-09-09)。コモネは従来の 0.15
firefly_z_amplitude = 0.15 if layout == "fu" else min(vdz(0.15), winch_max_speed_mps * (firefly_base_period * (1 - firefly_period_variance)) / math.pi)   # 高さの振幅（ハードウェア速度制約で控えめに）
firefly_z_period = 8.0            # 高さ変動の周期[秒]
firefly_z_noise_scale = 0.5       # 高さのノイズスケール

# ヨー回転パラメータ（通常時の微小な揺らぎ）
firefly_yaw_wander_speed = 5.0    # 通常時のゆるやかな回転[度/秒]
firefly_yaw_noise_scale = 0.3     # ノイズによる回転変化

# 色パラメータ
firefly_color_on = vector(0.7, 1.0, 0.3)   # 発光時の色（黄緑）
firefly_color_off = vector(0.02, 0.05, 0.01)  # 消灯時の色

# 検出半径
detect_radius_firefly = 0.0

# ========================================================
# MQTT セットアップ
# ========================================================
mqtt_client = mqtt.Client()

# ── Heartbeat 監視（通信不良検出）──
import threading
heartbeat_timeout = 30.0  # 秒: この間heartbeatが来なければ「死」と判定
_heartbeat_lock = threading.Lock()
_heartbeat_last_seen = {}   # {node_id: last_time}

_heartbeat_rx_count = 0

def _on_mqtt_message(client, userdata, msg):
    """fu/device/+/heartbeat を受信してノード生存状態を更新"""
    global _heartbeat_rx_count
    if msg.topic.startswith("fu/device/") and msg.topic.endswith("/heartbeat"):
        try:
            payload = json.loads(msg.payload)
            nid = int(payload.get("id", -1))
            if nid >= 0:
                with _heartbeat_lock:
                    _heartbeat_last_seen[nid] = time.time()
                _heartbeat_rx_count += 1
                if _heartbeat_rx_count <= 3:
                    print(f"[Heartbeat] node {nid} received (#{_heartbeat_rx_count})")
        except Exception as e:
            print(f"[Heartbeat] ERROR parsing: {e}")

def get_alive_node_ids():
    """heartbeat_timeout 以内にheartbeatが来たノードIDのセットを返す"""
    now = time.time()
    with _heartbeat_lock:
        return {nid for nid, t in _heartbeat_last_seen.items()
                if now - t < heartbeat_timeout}

def is_node_alive(node_id):
    """特定ノードが生存しているか"""
    alive = get_alive_node_ids()
    if not alive:
        return True  # heartbeatが1つも来ていない場合は全員生存扱い（テスト環境用）
    return node_id in alive

mqtt_client.on_message = _on_mqtt_message

# ブローカー接続: venue優先→ローカルにフォールバック。どちらも無ければ
# シミュレーションのみで続行(publishは黙って捨てられる)
_mqtt_hosts = ["192.168.1.2", "127.0.0.1"] if place == "venue" else ["127.0.0.1"]
MQTT_CONNECTED = False
for _h in _mqtt_hosts:
    try:
        mqtt_client.connect(_h, 1883, 60)
        MQTT_CONNECTED = True
        print(f"[MQTT] connected to {_h}")
        break
    except OSError as _e:
        print(f"[MQTT] {_h} に接続できず: {_e}")
if MQTT_CONNECTED:
    mqtt_client.subscribe("fu/device/+/heartbeat", 0)
    mqtt_client.loop_start()
else:
    print("[MQTT] ブローカーなしで続行(シミュレーションのみ)")
print(f"[Heartbeat] fu/device/+/heartbeat を監視開始 (timeout={heartbeat_timeout}s)")

# ========================================================
# 3Dビュー（左上）
# ========================================================
scene3d = canvas(
    width=1680, height=1050, # 一時的に拡大 (2026-11-03 シム確認用)。元: 1200x800

    background=color.gray(0.2),
    caption="",
    align='right',
    margin=10
)
scene3d.up       = vector(0,0,1)
scene3d.forward  = vector(-1,-1,-0.2)
scene3d.userspin = False

# ========================================================
# 上からビュー（右上）
# ========================================================
scene2d = canvas(
    width=300, height=200,
    background=color.gray(0.15),
    caption="",
    align='right',
    margin=10
)
scene2d.camera.projection = "orthographic"
scene2d.up            = vector(1,0,0)
scene2d.camera.axis   = vector(0,0,-1)
scene2d.lights = []

# ========================================================
# 床 (floor) の作成
# ========================================================
# 画面上の全エージェント範囲をあとで計算して centerX/centerY/span をセット
# → 先にダミーで作成しておき、後でサイズと位置を調整します
floor = box(canvas=scene3d,
            pos=vector(0,0,-0.01),
            size=vector(venue["room"][0], venue["room"][1], 0.02),
            color=color.gray(0.5),
            opacity=1.0)

ceiling = box(canvas=scene3d,
            pos=vector(0,0, maxZ + 0.21),
            size=vector(venue["room"][0], venue["room"][1], 0.02),
            color=color.gray(0.5),
            opacity=1.0,
            shininess=0)

# ========================================================
# UI（下段にまとめる）
# ========================================================
# UI 用キャンバス（サイズゼロにしても OK）
ui = canvas(
    width=0, height=0,
    background=color.white,
    caption="",
    align='left'
)

# ① 先に切り替え用コールバックを定義
def on_mode_select(m):
    global is_transitioning, transition_start
    
    # マニュアルモードから他のモードに切り替わる場合
    if mode_menu.selected == "マニュアルモード":
        clear_manual_commands()
    
    # ★追加：全エージェントの自律モードを解除し、リングを非表示に
    for ag in agents:
        if hasattr(ag, 'autonomous_mode'):
            ag.autonomous_mode = False
            ag.actual_pitch = ag.pitch
        if hasattr(ag, 'facing_base_z'):
            del ag.facing_base_z     # 向き合う: 再入場のたびに降下先を引き直す
            ag.facing_arrived = False
        if hasattr(ag, 'update_autonomous_indicator'):
            ag.update_autonomous_indicator()  # これで赤いリングが消える
    
    # 既存のトランジション処理
    is_transitioning = True
    transition_start = sim_time
    for ag in agents:
        ag.prev_z = ag.z
        ag.prev_yaw = ag.yaw
        ag.prev_pitch = ag.pitch
        ag.prev_color = ag.current_color

def clear_manual_commands():
    """
    マニュアルモードから他のモードに切り替わる際に
    手動制御のコマンドをすべてクリアする
    """
    global manual_commands, manual_global
    manual_commands.clear()
    manual_global.clear()
    print("[Manual] Commands cleared due to mode change")


# ② ドロップダウンを 1 回だけ生成し、すぐ隠す
modes = ["マニュアルモード",
         "魚群モード",
        # "蜂シマーモード",
         "天上天下モード",
         "回る天井",
         "向き合うモード",
         "ホタルモード",
         "The two of us",
         "見えない蝶々モード",
         "陣取りモード",
         "縮む部屋",
         "待機モード"]   # 鑑賞者不在のアイドル (/menu 10)。Max autoplay が人感で出し入れする
        #  "舞台挨拶モード"]
mode_menu = menu(
    choices=modes,
    index=0,
    bind=on_mode_select,
    canvas=ui
)
mode_menu.visible = False  # ←これだけで UI に表示されなくなる

# （以降はメインループ内で mode_menu.index を参照して on_mode_select を手動呼び出し）
wtext(text='<br><br>')

def toggle_sensor(b):
    global sensor_mode, sensor_people, audiences
    sensor_mode = not sensor_mode
    b.text = "Sensor ON" if sensor_mode else "Sensor OFF"
    print("Sensor mode =", sensor_mode)

    if sensor_mode:
        # 既存オブジェクトをすべて不可視にしてリストを空に
        for p in audiences + sensor_people:
            if hasattr(p, "body"):
                p.body.visible  = p.head.visible = False
                p.dot2d.visible = False
        audiences.clear()
        sensor_people.clear()       # まっさらに
    else:
        # シミュレーションに戻るとき：センサー用オブジェクトを消す
        for p in sensor_people:
            p.body.visible = p.head.visible = p.dot2d.visible = False
        sensor_people.clear()


sensor_btn = button(
    canvas=ui,
    text="Sensor OFF",        # 初期表示
    bind=toggle_sensor
)

# 縮む部屋: 仮想壁の3D描画トグル (シミュレータ専用。実機には壁は無い)
press_show_walls = True

def toggle_press_walls(b):
    global press_show_walls
    press_show_walls = not press_show_walls
    b.text = "壁表示 ON" if press_show_walls else "壁表示 OFF"

press_walls_btn = button(
    canvas=ui,
    text="壁表示 ON",
    bind=toggle_press_walls
)


# ========================================================
# Agent クラス
# ========================================================
class Agent:
    def __init__(self,i,j,x,y,z,nid,idx):
        self.i, self.j, self.x, self.y, self.z = i, j, x, y, z
        self.node_id = nid
        self.vz = 0
        self.idx = idx
        self.neighbors = []
        self.group = None  # 天上天下唯我独尊モード用

        # Boids LFO
        self.baseSepBias = random.uniform(0.8,1.2)
        self.baseCohBias = random.uniform(0.8,1.2)
        self.freqSep     = random.uniform(0.2,2.0)
        self.freqCoh     = random.uniform(0.2,2.0)
        self.ampSep      = random.uniform(0.1,0.5)
        self.ampCoh      = random.uniform(0.1,0.5)

        self.yaw   = random.uniform(0,360)
        self.pitch = random.uniform(-60,60)

        self.drop_time  = float('-inf')   # ← 追加：これで常に存在
        self.drop_total = 0.0

        # ダウンライトの明るさ変数を追加
        self.downlight_brightness = 0.0  # 0.0-1.0の範囲
        self.target_downlight = 0.0      # イージング用の目標値

        # 自律制御モード用
        self.autonomous_mode = False  # 自律制御は無効化
        self.actual_pitch = self.pitch  # 実際の表示用pitch

        # 筒の端の表示用リング（赤い輪）
        self.end_ring_front = ring(
            canvas=scene3d,
            pos=vector(x, y, z),
            axis=self.compute_axis(),
            radius=agent_radius * 1.2,  # 少し大きめ
            thickness=agent_radius * 0.2,
            color=color.red,
            visible=False  # 初期は非表示
        )

        # 2Dビューでの自律モード表示（オプション）
        self.auto_indicator_2d = sphere(
            canvas=scene2d,
            pos=vector(self.x, self.y, 0.1),  # LEDより上のレイヤー
            radius=agent_radius * 0.5,
            color=color.red,
            emissive=True,
            visible=False
        )
        # 2Dビューにダウンライト表示用の円を追加
        # LEDよりも下のレイヤー（z=-0.2）に配置
        self.downlight_2d = cylinder(
            canvas=scene2d,
            pos=vector(self.x, self.y, -0.2),  # LEDより下
            axis=vector(0, 0, 0.01),  # 薄い円柱
            radius=agent_radius * 3,   # エージェントより大きめの円
            color=vector(1, 1, 0.8),   # 暖色系の光
            opacity=0.0,               # 初期は透明
            emissive=True              # 発光
        )

        # デッドノード表示用リング（2Dビュー、赤い×印）
        self.dead_marker_2d = ring(
            canvas=scene2d,
            pos=vector(self.x, self.y, 0.3),  # LED より上
            axis=vector(0, 0, 1),
            radius=agent_radius * 2.0,
            thickness=agent_radius * 0.35,
            color=vector(1, 0.15, 0.15),
            emissive=True,
            visible=False
        )

        # 3D body + cable
        ax  = self.compute_axis() * agent_length
        ctr = vector(x,y,z)
        self.body = cylinder(canvas=scene3d,
                     pos=ctr-ax/2, axis=ax,
                     radius=agent_radius,
                     color=color.red,        # ← 初期色は赤
                     shininess=0)            # ← これでマット感アップ

        self.cable= cylinder(canvas=scene3d,
                             pos=ctr,
                             axis=vector(0,0,maxZ-z),
                             radius=cable_radius, color=color.gray(0.5))
        # 2D dot
        # ─── Audience クラスの 2D 部分 ─────────────────
        # self.dot2d = sphere(
        #     canvas=scene2d,
        #     pos=vector(self.x, self.y, 0),
        #     radius=agent_radius,
        #     color=color.white,
        #     emissive=True,    # ← ここを追加
        #     opacity=0.8)   

        # LEDs
        self.leds = []
        u = ax.norm()
        for t in (-0.5, 0.0, 0.5):
            p3 = ctr + u*(agent_length*t)
            ld3 = sphere(canvas=scene3d, pos=p3,
                         radius=led_radius,
                         emissive=True, color=color.black)
            ld2 = sphere(canvas=scene2d,
                         pos=vector(x+u.x*agent_length*t,
                                    y+u.y*agent_length*t, 0),
                         radius=led_radius,
                         emissive=True, color=color.black)
            self.leds.append((ld3, ld2, t))

        # RGB LED の色  
        self.current_color = vector(0,0,0)  # ← 追加
        self.target_color  = vector(0,0,0)   # 目標色（グループごとに再設定）

        # トランジション用
        self.prev_z     = self.z
        self.prev_yaw   = self.yaw
        self.prev_pitch = self.pitch
        self.prev_color = vector(0,0,0)

        # トラッキング用ターゲット角度（Noneなら検出ナシ）
        self.target_yaw   = None
        self.target_pitch = None

    # def compute_axis(self):
    #     pr, yr = math.radians(self.pitch), math.radians(self.yaw)
    #     return vector(math.cos(pr)*math.cos(yr),
    #                   math.cos(pr)*math.sin(yr),
    #                   math.sin(pr))
    def compute_axis(self):
        # 自律モード時は実際の表示用pitchを使用
        if hasattr(self, 'autonomous_mode') and self.autonomous_mode:
            pr = math.radians(self.actual_pitch)
        else:
            pr = math.radians(self.pitch)
        
        yr = math.radians(self.yaw)
        return vector(math.cos(pr)*math.cos(yr),
                      math.cos(pr)*math.sin(yr),
                      math.sin(pr))
    
    def update_autonomous_indicator(self):
        """自律モードのビジュアル表示を更新"""
        if self.autonomous_mode:
            # 筒の両端に赤いリングを表示
            ax = self.compute_axis() * agent_length
            ctr = vector(self.x, self.y, self.z)
            
            # 前端と後端の位置
            front_pos = ctr + ax/2
            back_pos = ctr - ax/2
            
            self.end_ring_front.pos = front_pos
            self.end_ring_front.axis = ax.norm() * 0.01  # 薄いリング
            self.end_ring_front.visible = True
            
            # self.end_ring_back.pos = back_pos
            # self.end_ring_back.axis = ax.norm() * 0.01
            # self.end_ring_back.visible = True
            
            # 2Dビューの更新
            self.auto_indicator_2d.visible = True
            self.auto_indicator_2d.pos = vector(self.x, self.y, 0.1)
        else:
            # 通常モード：リングを非表示
            self.end_ring_front.visible = False
            # self.end_ring_back.visible = False
            self.auto_indicator_2d.visible = False
    
    def update_boids(self, t):
        fs = fc = cnt = 0
        for idx in self.neighbors:
            if 0 <= idx < len(agents):
                nb   = agents[idx]
                dz   = self.z - nb.z
                dist = abs(dz)
                if dist < sepDist:
                    fs += (sepDist - dist)*(1 if dz>=0 else -1)
                fc += nb.z; cnt += 1
        dynS = self.baseSepBias * (1 + self.ampSep * math.sin(2*math.pi*self.freqSep*t))
        dynC = self.baseCohBias * (1 + self.ampCoh * math.sin(2*math.pi*self.freqCoh*t))
        fs *= separationFactor * dynS
        coh = ((fc/cnt - self.z)*cohesionFactor * dynC) if cnt>0 else 0
        self.vz = max(-1, min(1, self.vz + (fs+coh)*0.01))*0.95
        self.z  = max(minZ, min(maxZ, self.z + self.vz))

    def update(self, ty, tp, t, dt):
        # Boids Z
        self.update_boids(t)
        # Wave Z
        w = pnoise2(self.i*waveScale + t, self.j*waveScale + t)
        tgtZ = (w + 1)/2 * (maxZ - minZ) + minZ
        self.z += (tgtZ - self.z) * waveStrength * dt
        self.z = max(minZ, min(maxZ, self.z))
        # FlowNoise yaw/pitch
        tp = max(-60, min(60, tp))
        self.yaw   += ((ty - self.yaw + 540)%360 - 180)*0.1
        self.pitch += ((tp - self.pitch + 540)%360 - 180)*0.1
        # Update geometry
        ax  = self.compute_axis()*agent_length
        ctr = vector(self.x, self.y, self.z)
        self.body.pos  = ctr - ax/2;  self.body.axis = ax
        self.cable.pos = ctr;         self.cable.axis = vector(0,0,maxZ-self.z)
        # self.dot2d.pos = vector(self.x, self.y, 0)
        # LEDs follow position
        u = ax.norm()
        for ld3, ld2, t in self.leds:
            ld3.pos = ctr + u*(agent_length*t)
            ld2.pos = vector(self.x + u.x*agent_length*t,
                             self.y + u.y*agent_length*t, 0)

    def display(self):
        self.body.visible  = True
        self.cable.visible = showPole


    def set_leds(self):
        # 1) 波の明るさ（0..1）
        b_noise = (pnoise2(self.i*waveScale + noise_time,
                           self.j*waveScale + noise_time) + 1)/2
        brightness = min(1.0, max(0.0, b_noise * led_amp))

        # 2) HSV→RGB で「純色」を作る
        hue = (base_hue
               + (self.j/(COLS-1)) * hue_span
               + hue_vari * math.sin(noise_time*hue_speed)) % 1.0
        sat = base_sat
        val = 1.0   # 明度は常に最大１にしておく
        r0, g0, b0 = colorsys.hsv_to_rgb(hue, sat, val)
        pure_color = vector(r0, g0, b0)

        # 3) 明るさを掛ける → 最終色
        final_color = pure_color * brightness
        self.current_brightness = brightness


        # 4) シリンダー・LED球体に反映
        self.body.color = final_color
        for ld3, ld2, _ in self.leds:
            ld3.color = ld2.color = final_color

        # 5) 自分の最新色を保存しておく
        self.current_color = final_color
        self.current_brightness = brightness

    def update_tenge(self, t, dt):
        global current_sine_freq

        # 1) 周波数を滑らかに追従（時定数 τ=1秒）
        tau   = 1.0
        alpha = dt / (tau + dt)
        current_sine_freq += (target_sine_freq - current_sine_freq) * alpha

        # 2) グループでフェーズを決定（A=0, B=π）
        phase = 0.0 if self.group == "A" else math.pi

        # 3) 正弦波値を取得
        sinv = math.sin(2 * math.pi * current_sine_freq * t + phase)

        # 4) グループごとの高さレンジを設定
        if self.group == "A":
            min_h, max_h = vz(1.5), maxZ
        else:
            min_h, max_h = vz(2.0), maxZ

        # 5) 中央と振幅を計算して z を更新
        mid_h = (min_h + max_h) / 2
        amp_h = (max_h - min_h) / 2
        self.z = mid_h + amp_h * sinv
        # 念のため clamp
        self.z = max(min_h, min(self.z, maxZ))

        # 6) Group B のみ向き（yaw/pitch）をイージング
        if self.group == "B":
            others = [o for o in agents if o.group != self.group]
            if others:
                target = min(others, key=lambda o: (o.x-self.x)**2 + (o.y-self.y)**2)
                dx, dy, dz = target.x-self.x, target.y-self.y, target.z-self.z
                target_yaw   = math.degrees(math.atan2(dy, dx))
                horiz_dist   = math.hypot(dx, dy)
                target_pitch = math.degrees(math.atan2(dz, horiz_dist))

                # yaw 差を -180..+180° に正規化
                dyaw = ((target_yaw - self.yaw + 540) % 360) - 180
                k = min(1.0, ease_speed * dt)
                self.yaw   += dyaw   * k
                self.pitch += (target_pitch - self.pitch) * k

        # 7) 3D ジオメトリ更新
        ax  = self.compute_axis() * agent_length
        ctr = vector(self.x, self.y, self.z)
        self.body.pos   = ctr - ax/2
        self.body.axis  = ax
        self.cable.pos  = ctr
        self.cable.axis = vector(0, 0, maxZ - self.z)

        # 8) 2D ドット更新
        # self.dot2d.pos = vector(self.x, self.y, 0)

        # 9) LEDs を本体に追従させる
        u = ax.norm()
        for ld3, ld2, offset in self.leds:
            ld3.pos = ctr + u * (agent_length * offset)
            ld2.pos = vector(
                self.x + u.x * (agent_length * offset),
                self.y + u.y * (agent_length * offset),
                0
            )



    def set_leds_tenge(self, t, dt):
        # 1) グループで色相を決定
        base_h = (t * color_speed) % 1.0
        if self.group == "A":
            hue = base_h
        else:
            hue = (base_h + 0.5) % 1.0

        # 2) HSV→RGB
        r, g, b = colorsys.hsv_to_rgb(hue, 1.0, 1.0)
        self.target_color = vector(r, g, b)

        # 3) イージングで現在色を更新
        k = min(1.0, ease_color_speed * dt)
        self.current_color += (self.target_color - self.current_color) * k

        # 4) 3D 本体と LEDs に反映
        self.body.color = self.current_color
        for ld3, ld2, _ in self.leds:
            ld3.color = self.current_color
            ld2.color = self.current_color

    def on_mode_select(m):
        global is_transitioning, transition_start
        # --- 既存の UI 表示制御はそのまま ---
        # トランジション開始
        is_transitioning = True
        transition_start = sim_time
        # 各エージェントの現在ステートを保存
        for ag in agents:
            ag.prev_z     = ag.z
            ag.prev_yaw   = ag.yaw
            ag.prev_pitch = ag.pitch
            ag.prev_color = ag.current_color
# ========================================================
# 見えない蝶々クラス（花に止まる機能付き）
# ========================================================
class InvisibleButterfly:
    def __init__(self, center_x, center_y, area_radius):
        """
        center_x, center_y: エリアの中心座標
        area_radius: 蝶が飛び回るエリアの半径
        """
        self.center_x = center_x
        self.center_y = center_y
        self.area_radius = area_radius
        
        # 初期位置
        self.x = center_x
        self.y = center_y
        self.z = butterfly_z_base
        
        # 移動方向（ラジアン）
        self.heading = random.uniform(0, 2 * math.pi)
        
        # ノイズ用の時間オフセット
        self.noise_time = random.random() * 1000
        
        # 状態管理
        self.state = "flying"
        self.state_start_time = 0.0
        self.next_rest_time = 0.0
        self.rest_duration = 0.0
        
        # 休憩位置（花の位置）
        self.rest_x = center_x
        self.rest_y = center_y
        self.rest_z = butterfly_rest_z
        
        # 着陸・離陸用の開始位置
        self.transition_start_x = 0.0
        self.transition_start_y = 0.0
        self.transition_start_z = 0.0

        # 前回の位置
        self.prev_x = self.x
        self.prev_y = self.y
        self.prev_z = self.z
        
        # 3D表示用
        self.visual = sphere(
            canvas=scene3d,
            pos=vector(self.x, self.y, self.z),
            radius=0.15,
            color=color.magenta,
            opacity=0.3,
            emissive=True
        )
        
        # 2D表示用
        self.visual_2d = sphere(
            canvas=scene2d,
            pos=vector(self.x, self.y, 0.2),
            radius=0.1,
            color=color.magenta,
            opacity=0.5,
            emissive=True
        )
        
        # 花の位置を示すマーカー
        self.flower_marker = cylinder(
            canvas=scene3d,
            pos=vector(self.x, self.y, 0),
            axis=vector(0, 0, 0.1),
            radius=0.2,
            color=vector(0.8, 0.3, 0.5),
            opacity=0.0,
            emissive=True
        )
    
    def initialize_timing(self, current_time):
        """タイミングの初期化"""
        self.state_start_time = current_time
        self.next_rest_time = current_time + random.uniform(
            butterfly_rest_interval_min, 
            butterfly_rest_interval_max
        )
        print(f"[蝶] 次の休憩予定: {self.next_rest_time - current_time:.1f}秒後")
    
    def choose_flower_position(self):
        """花の位置をランダムに選ぶ（エリア内）"""
        angle = random.uniform(0, 2 * math.pi)
        radius = random.uniform(0.3, self.area_radius * 0.7)
        self.rest_x = self.center_x + math.cos(angle) * radius
        self.rest_y = self.center_y + math.sin(angle) * radius
        self.rest_z = butterfly_rest_z + random.uniform(-0.2, 0.2)
        print(f"[蝶] 花の位置を選択: ({self.rest_x:.1f}, {self.rest_y:.1f}, {self.rest_z:.1f})")
    
    def update(self, t, dt):
        """蝶の位置と状態を更新"""
        
        # ========================================================
        # 1) 状態遷移の判定（最初にチェック）
        # ========================================================
        if self.state == "flying":
            # ★休憩時間になったら着陸開始
            if t >= self.next_rest_time:
                self.state = "landing"
                self.state_start_time = t
                self.transition_start_x = self.x
                self.transition_start_y = self.y
                self.transition_start_z = self.z
                self.choose_flower_position()
                self.rest_duration = random.uniform(
                    butterfly_rest_duration_min,
                    butterfly_rest_duration_max
                )
                print(f"[蝶] 着陸開始 → 休憩時間: {self.rest_duration:.1f}秒")
        
        # ========================================================
        # 2) 各状態の処理
        # ========================================================
        if self.state == "flying":
            # より有機的な飛行パターン
            
            # 複数のノイズレイヤーで方向を決定
            heading_slow = pnoise2(
                self.noise_time * 0.05,
                self.x * 0.1
            ) * math.pi * 0.5
            
            heading_mid = pnoise2(
                self.noise_time * 0.2 + 100,
                self.y * 0.1 + 100
            ) * math.pi * 0.3
            
            heading_fast = pnoise2(
                self.noise_time * 0.8 + 200,
                (self.x + self.y) * 0.2
            ) * math.pi * 0.15
            
            heading_change = heading_slow + heading_mid + heading_fast
            
            # たまに急な方向転換
            if random.random() < 0.005:
                sudden_turn = random.uniform(-math.pi * 0.7, math.pi * 0.7)
                self.heading += sudden_turn
                print(f"[蝶] 急旋回! {math.degrees(sudden_turn):.0f}度")
            else:
                self.heading += heading_change * dt
            
            # 速度の緩急
            speed_wave_slow = (pnoise1(self.noise_time * 0.08) + 1) / 2
            speed_wave_mid = (pnoise1(self.noise_time * 0.25 + 50) + 1) / 2
            speed_factor = speed_wave_slow * 0.7 + speed_wave_mid * 0.3
            current_speed = butterfly_speed_min + (butterfly_speed - butterfly_speed_min) * speed_factor
            
            # ホバリング
            hover_value = pnoise1(self.noise_time * 0.15 + 100)
            if hover_value > 0.75:
                hover_strength = (hover_value - 0.75) / 0.25
                current_speed *= (1.0 - hover_strength * 0.9)
            
            # 移動
            self.x += math.cos(self.heading) * current_speed * dt
            self.y += math.sin(self.heading) * current_speed * dt
            
            # エリア境界での自然な方向転換
            dist_from_center = math.hypot(self.x - self.center_x, self.y - self.center_y)
            
            if dist_from_center > self.area_radius * 0.7:
                boundary_factor = (dist_from_center - self.area_radius * 0.7) / (self.area_radius * 0.3)
                boundary_factor = min(1.0, boundary_factor)
                
                to_center = math.atan2(self.center_y - self.y, self.center_x - self.x)
                offset_angle = random.uniform(-0.5, 0.5)
                target_heading = to_center + offset_angle
                
                angle_diff = ((target_heading - self.heading + math.pi) % (2 * math.pi)) - math.pi
                self.heading += angle_diff * 0.15 * boundary_factor
            
            # 高さの変動
            z_wave1 = math.sin(self.noise_time * 0.3) * butterfly_z_amplitude * 0.4
            z_wave2 = math.sin(self.noise_time * 0.7 + 2.5) * butterfly_z_amplitude * 0.3
            z_flutter = math.sin(self.noise_time * butterfly_flutter_freq * 2 * math.pi) * butterfly_flutter_amp
            z_noise = pnoise2(self.noise_time * 0.2, self.x * 0.1 + self.y * 0.1) * 0.15
            
            speed_ratio = current_speed / butterfly_speed
            z_flutter_adjusted = z_flutter * (0.3 + 0.7 * speed_ratio)
            
            target_z = butterfly_z_base + z_wave1 + z_wave2 + z_flutter_adjusted + z_noise
            
            self.z += (target_z - self.z) * 0.1
            self.z = max(0.5, min(1.5, self.z))
        
        elif self.state == "landing":
            # 着陸中（2秒かけて花に降りる）
            landing_duration = 2.0
            elapsed = t - self.state_start_time
            
            if elapsed >= landing_duration:
                self.state = "resting"
                self.state_start_time = t
                self.x = self.rest_x
                self.y = self.rest_y
                self.z = self.rest_z
                self.flower_marker.opacity = 0.4
                print(f"[蝶] 花に止まった（蜜を吸い中）")
            else:
                # イージングで花に向かって降下
                progress = elapsed / landing_duration
                if progress < 0.5:
                    eased = 4 * progress * progress * progress
                else:
                    eased = 1 - pow(-2 * progress + 2, 3) / 2
                
                self.x = self.transition_start_x + (self.rest_x - self.transition_start_x) * eased
                self.y = self.transition_start_y + (self.rest_y - self.transition_start_y) * eased
                self.z = self.transition_start_z + (self.rest_z - self.transition_start_z) * eased
        
        elif self.state == "resting":
            # 休憩中（花で蜜を吸っている）
            elapsed = t - self.state_start_time
            
            if elapsed >= self.rest_duration:
                self.state = "taking_off"
                self.state_start_time = t
                self.transition_start_x = self.x
                self.transition_start_y = self.y
                self.transition_start_z = self.z
                self.flower_marker.opacity = 0.0
                print(f"[蝶] 離陸開始")
            else:
                # 休憩中は微かに揺れる程度
                flutter = math.sin(t * 3) * 0.02
                self.z = self.rest_z + flutter
        
        elif self.state == "taking_off":
            # 離陸中（1.5秒かけて飛び立つ）
            takeoff_duration = 1.5
            elapsed = t - self.state_start_time
            
            if elapsed >= takeoff_duration:
                self.state = "flying"
                self.state_start_time = t
                self.next_rest_time = t + random.uniform(
                    butterfly_rest_interval_min,
                    butterfly_rest_interval_max
                )
                print(f"[蝶] 飛行再開 → 次の休憩: {self.next_rest_time - t:.1f}秒後")
            else:
                # イージングで上昇
                progress = elapsed / takeoff_duration
                eased = 1 - pow(1 - progress, 3)
                
                target_z = butterfly_z_base
                self.z = self.transition_start_z + (target_z - self.transition_start_z) * eased
                
                # XY方向にも少し動き始める
                self.x += math.cos(self.heading) * butterfly_speed * dt * eased
                self.y += math.sin(self.heading) * butterfly_speed * dt * eased
        
        # ========================================================
        # 3) 共通処理
        # ========================================================
        # ノイズ時間を進める
        self.noise_time += dt
        
        # 表示を更新
        self.visual.pos = vector(self.x, self.y, self.z)
        self.visual_2d.pos = vector(self.x, self.y, 0.2)
        
        # 花のマーカー位置を更新
        if self.state in ["landing", "resting"]:
            self.flower_marker.pos = vector(self.rest_x, self.rest_y, 0)
        
        # 状態に応じて蝶の色を変える
        if self.state == "resting":
            self.visual.color = vector(1, 0.5, 0.8)
            self.visual.radius = 0.12
        else:
            self.visual.color = color.magenta
            self.visual.radius = 0.15
    
    def is_resting(self):
        return self.state in ["resting", "landing"]
    
    def is_flying(self):
        return self.state == "flying"
    
    def get_state(self):
        return self.state
    
    def set_visible(self, visible):
        self.visual.visible = visible
        self.visual_2d.visible = visible
        if not visible:
            self.flower_marker.opacity = 0.0
    
    def get_position(self):
        return (self.x, self.y, self.z)
    

# ─── Audience クラス定義（頭に球、円柱を 0.3m 短く、2D は下レイヤー） ─────────
class Audience:
    def __init__(self, canvas3d, canvas2d, x_range, y_range,
                 height=1.6, radius=0.2, speed=0.5):
        """
        canvas3d: 3Dシーン
        canvas2d: 2D上からビュー
        x_range, y_range: (min, max) 座標域
        height: 全体の高さ[m]
        radius: 半径[m]
        speed: 移動速度[m/s]
        """
        self.xmin, self.xmax = x_range
        self.ymin, self.ymax = y_range
        self.height = height
        self.radius = radius
        self.speed  = speed

        # 円柱本体は head の分だけ短く
        self.cyl_h = self.height - 0.3

        # 初期位置
        self.x = random.uniform(self.xmin, self.xmax)
        self.y = random.uniform(self.ymin, self.ymax)

        # 3D 円柱（体幹）
        self.body = cylinder(
            canvas=canvas3d,
            pos=vector(self.x, self.y, 0),
            axis=vector(0, 0, self.cyl_h),
            radius=self.radius,
            color=color.white,
            opacity=0.8
        )
        # 3D 頭部：球の中心を円柱の天端 + 半径 に
        self.head = sphere(
            canvas=canvas3d,
            pos=vector(self.x, self.y, self.cyl_h + self.radius),
            radius=self.radius,
            color=color.white,
            opacity=0.8
        )
        # 2D 表示（下レイヤーにするため z<0 に）
        self.dot2d = sphere(
            canvas=canvas2d,
            pos=vector(self.x, self.y, -0.1),
            radius=self.radius,  # ← 半径を 2 倍に
            color=color.white,           # ← 鮮やかな赤に
            emissive=True,             # ← 自発光に
            opacity=0.5                # ← 透過なしに
        )
        self.noise_t = random.random() * 1000  # 個体差をつけるオフセット

    def update(self, dt):
        # 1) ノイズ時間を進める
        self.noise_t += dt * audience_noise_speed

        # 1.5) 速度変動（Perlinノイズ＋振幅パラメータ）
        delta = pnoise1(self.noise_t * 0.5)  # -1..+1
        self.current_speed = self.speed * (1 + audience_speed_amp * delta * 0.5)

        # 2) 移動方向のノイズ取得（スケールを調整して振動を減らす）
        n = pnoise2(self.x * audience_noise_scale * 0.5, self.noise_t)
        base_angle = n * 2 * math.pi

        # ★ 3) 改善版：中心への緩やかな引力を追加
        center_x = (self.xmin + self.xmax) / 2
        center_y = (self.ymin + self.ymax) / 2
        to_center_x = center_x - self.x
        to_center_y = center_y - self.y
        dist_from_center = math.hypot(to_center_x, to_center_y)
        
        # エリアの半径
        area_radius = min((self.xmax - self.xmin) / 2, (self.ymax - self.ymin) / 2)
        
        # 中心から離れるほど強くなる引力（0.0〜0.2に減少）
        if dist_from_center > 0.01:
            center_pull = min(0.2, (dist_from_center / area_radius) * 0.2)
            center_angle = math.atan2(to_center_y, to_center_x)
            
            # ベース角度と中心への角度をブレンド
            angle = base_angle * (1 - center_pull) + center_angle * center_pull
        else:
            angle = base_angle

        # 4) 基本移動量の初期化
        dx = 0.0
        dy = 0.0

        # ★ 5) 他の観客との衝突回避（先に計算して振動を防ぐ）
        separation_radius = self.radius * 3.0  # 分離を始める距離
        min_sep = self.radius * 2.2  # 最小許容距離
        
        for other in audiences:
            if other is self: continue
            dist = math.hypot(self.x - other.x, self.y - other.y)
            
            if dist < separation_radius and dist > 1e-3:
                # 反発ベクトル
                ux = (self.x - other.x) / dist
                uy = (self.y - other.y) / dist
                
                # 距離に応じた反発力（近いほど強い）
                if dist < min_sep:
                    # 強い反発
                    force = 2.0 * (1 - dist / min_sep)
                else:
                    # 緩やかな反発
                    force = 0.5 * (1 - (dist - min_sep) / (separation_radius - min_sep))
                
                dx += ux * force * self.current_speed * dt
                dy += uy * force * self.current_speed * dt

        # 6) 基本的な移動を追加（衝突回避の後）
        dx += math.cos(angle) * self.current_speed * dt * 0.7  # 基本移動を少し抑制
        dy += math.sin(angle) * self.current_speed * dt * 0.7

        # ★ 7) 壁の処理（シンプル化）
        wall_threshold = self.radius * 2.5
        wall_force = 1.5
        
        # 各壁からの距離
        dist_left = self.x - self.xmin
        dist_right = self.xmax - self.x
        dist_bottom = self.y - self.ymin
        dist_top = self.ymax - self.y
        
        # 壁に近い時の反発
        if dist_left < wall_threshold:
            dx += (wall_threshold - dist_left) / wall_threshold * wall_force * dt
        if dist_right < wall_threshold:
            dx -= (wall_threshold - dist_right) / wall_threshold * wall_force * dt
        if dist_bottom < wall_threshold:
            dy += (wall_threshold - dist_bottom) / wall_threshold * wall_force * dt
        if dist_top < wall_threshold:
            dy -= (wall_threshold - dist_top) / wall_threshold * wall_force * dt

        # ★ 8) 速度制限（振動防止）
        speed_limit = self.current_speed * dt * 1.5
        current_speed = math.hypot(dx, dy)
        if current_speed > speed_limit:
            dx = dx / current_speed * speed_limit
            dy = dy / current_speed * speed_limit

        # 9) 移動量を反映
        new_x = self.x + dx
        new_y = self.y + dy
        
        # ★ 10) 最終的な衝突チェック（他の観客と重ならないように）
        position_valid = True
        for other in audiences:
            if other is self: continue
            future_dist = math.hypot(new_x - other.x, new_y - other.y)
            if future_dist < self.radius * 2:
                position_valid = False
                break
        
        # 位置が有効な場合のみ更新
        if position_valid:
            self.x = new_x
            self.y = new_y
        
        # 壁の境界内に収める
        margin = self.radius
        self.x = min(max(self.x, self.xmin + margin), self.xmax - margin)
        self.y = min(max(self.y, self.ymin + margin), self.ymax - margin)

        # 11) 3D 体幹・頭部更新
        self.body.pos = vector(self.x, self.y, 0)
        self.head.pos = vector(self.x, self.y, self.cyl_h + self.radius)

        # 12) 2D ドット更新
        self.dot2d.pos = vector(self.x, self.y, -0.1)





# ========================================================
# Agent 作成＋隣接設定
# ========================================================
agents = []
with open(node_file, newline="") as f:
    for k, row in enumerate(csv.DictReader(f)):
        i, j = divmod(k, COLS)
        # IAMAS: 起動時から全コレオ共通の床1.8より上に置く (下から這い上がる絵を避ける)
        _z_floor = 1.8 if layout == "iamas" else minZ
        z = random.uniform(_z_floor + agent_length/2, maxZ - agent_length/2)
        node_x, node_y = float(row["x"]), float(row["y"])
        # iamas: 配置キープラン(U-01)でユニットは東西向き = node_nmw.csv の向きそのまま (+x=東)。回転不要 (2026-10-22)
        # row["id"] に加えて、enumerate の k を idx として渡す
        agents.append(Agent(i, j,
                            node_x, node_y,
                            z,
                            int(row["id"]),
                            idx=k))
for ag in agents:
    i, j = ag.i, ag.j
    nbrs = [(i-1,j), (i+1,j), (i,j-1), (i,j+1)]
    nbrs += ([(i-1,j-1),(i+1,j-1)] if i%2==0 else [(i-1,j+1),(i+1,j+1)])
    ag.neighbors = [ni*COLS + nj for ni,nj in nbrs if 0 <= nj < COLS]  # 列の端で隣の行に回り込まない


# ========================================================
# カメラ中心＆2Dビュー調整
# ========================================================
minX, maxX = min(a.x for a in agents), max(a.x for a in agents)
minY, maxY = min(a.y for a in agents), max(a.y for a in agents)
centerX, centerY = (minX+maxX)/2, (minY+maxY)/2
span = max(maxX-minX, maxY-minY)
agent_max_r = max(math.hypot(a.x - centerX, a.y - centerY) for a in agents)   # 中心から一番遠いロボットまでの距離 [m]
# 観客が動ける範囲 (会場設定があればそれ、なければロボット配置の広さ)
aud_span_x, aud_span_y = venue["audience_area"] or (span, span)

scene3d.center = vector(centerX, centerY, (minZ+maxZ)/2)
scene2d.center = vector(centerX, centerY, 0)
scene2d.range  = span * 0.4

# カメラ中心＆2Dビュー調整のあと
# Audience の初期化
x_range = (centerX - aud_span_x/2, centerX + aud_span_x/2)
y_range = (centerY - aud_span_y/2, centerY + aud_span_y/2)
audiences = []  # 最初は空


# ───────────────────────────────────────────────
# 受信した座標をどう使うかはプロジェクト側で実装
# ───────────────────────────────────────────────
sensor_person = None        # 1 人だけ描画する想定（複数なら list に）


def handle_audience(coords_list: list[tuple[float, float]]):
    """
    coords_list … [(x,y), (x,y), …]  0 人なら空リスト
    """
    global sensor_people, audiences, last_aud_msg_time
    last_aud_msg_time = sim_time

    if not sensor_mode:
        return                       # OFF のときは無視

    # (A) 人数合わせ
    n_recv, n_curr = len(coords_list), len(sensor_people)
    if n_recv > n_curr:                      # 追加生成
        x_range = (centerX - aud_span_x/2, centerX + aud_span_x/2)
        y_range = (centerY - aud_span_y/2, centerY + aud_span_y/2)
        for _ in range(n_recv - n_curr):
            sensor_people.append(
                Audience(scene3d, scene2d,
                         x_range, y_range,
                         height=1.7, radius=0.15, speed=0.0)
            )
    elif n_recv < n_curr:                    # 余分を隠す
        for p in sensor_people[n_recv:]:
            p.body.visible = p.head.visible = p.dot2d.visible = False
        sensor_people[:] = sensor_people[:n_recv]

    # (B) 座標更新
    for (x, y), person in zip(coords_list, sensor_people):
        person.x, person.y = x, y
        person.body.pos = vector(x, y, 0)
        person.head.pos = vector(x, y, person.cyl_h + person.radius)
        person.dot2d.pos = vector(x, y, -0.1)
        person.body.visible = person.head.visible = person.dot2d.visible = True

    # (C) ほかのロジックが audiences を見る場合に備えて同期
    audiences = sensor_people



# 2. ダウンライト表示を更新する関数：
def update_downlight_display(agent):
    """
    ダウンライトの明るさを2Dビューに可視化
    """
    # 明るさに応じて不透明度を設定（0-1の範囲）
    opacity = agent.downlight_brightness * 0.8  # 最大でも80%の不透明度
    
    # 2D表示の更新
    agent.downlight_2d.opacity = opacity
    
    # 明るさに応じて色も少し変化（暗い時は赤っぽく、明るい時は白っぽく）
    agent.downlight_2d.color = vector(
        1.0,
        0.8 + 0.2 * agent.downlight_brightness,
        0.6 + 0.4 * agent.downlight_brightness
    )


def handle_sound_source(coords):
    x, y = coords
    # 例: ロボットの向きを音源方向に
    print(f"[SOUND]    x={x:.2f} m, y={y:.2f} m")

def update_scene(dt):
    """
    1 フレーム分のシミュレーション / レンダリング / 通信 をまとめて行う。
    既存の VPython 描画や MQTT publish があるならここに入れる。
    """
    pass  # ←既存の描画・物理計算などに置き換える

def toggle_sensor(b):
    global sensor_mode, sensor_person
    sensor_mode = not sensor_mode
    b.text = "Sensor ON" if sensor_mode else "Sensor OFF"
    print("Sensor mode =", sensor_mode)

    if not sensor_mode and sensor_person:
        # センサーモードを OFF にしたら観客オブジェクトを消す
        sensor_person.body.visible  = False
        sensor_person.head.visible  = False
        sensor_person.dot2d.visible = False
        # --- 旧 ---
        sensor_person = None
        # --- 新 ---
        sensor_people: list[Audience] = []

# ─── ジオメトリ＆LED 同期関数 ─────────────────────────────
def update_geometry(ag):
    axis = ag.compute_axis() * agent_length
    ctr  = vector(ag.x, ag.y, ag.z)
    ag.body.pos,  ag.body.axis  = ctr - axis/2, axis
    ag.cable.pos, ag.cable.axis = ctr, vector(0,0, maxZ - ag.z)
    u = axis.norm()
    for ld3, ld2, off in ag.leds:
        ld3.pos = ctr + u * (agent_length * off)
        ld2.pos = vector(ag.x + u.x * (agent_length * off),
                         ag.y + u.y * (agent_length * off),
                         0)
# 補助関数：frange（任意の間隔でグリッドサーチ）
def frange(start, stop, step):
    x = start
    while x <= stop:
        yield x
        x += step

# ========================================================
# 自律制御判定用の関数（グローバル）
# ========================================================

def check_autonomous_mode(agent, audiences, autonomous_threshold=1.5):
    """
    エージェントが観客に近く、かつ正面を向いている場合に自律モードを有効化
    
    Parameters:
    - agent: エージェントオブジェクト
    - audiences: 観客リスト
    - autonomous_threshold: 自律モードに入る距離閾値[m]
    
    Returns:
    - should_be_autonomous: 自律モードにすべきかどうか
    - target_pitch: 自律制御時の目標pitch角度（通常時はNone）
    """
    closest = None
    min_dist = float('inf')
    
    # 最も近い観客を探す
    for person in audiences:
        dist = math.hypot(person.x - agent.x, person.y - agent.y)
        if dist < min_dist:
            min_dist = dist
            closest = person
    
    if closest and min_dist < autonomous_threshold:
        # 観客への方向を計算
        dx = closest.x - agent.x
        dy = closest.y - agent.y
        target_yaw = math.degrees(math.atan2(dy, dx))
        # 現在の向きと目標方向の差
        yaw_diff = abs(((target_yaw - agent.yaw + 540) % 360) - 180)
        # 正面を向いている（±30度以内）場合に自律モードON
        if yaw_diff < 30:
            # 観客の高さを考慮したpitch計算
            dz = closest.height - agent.z
            horiz_dist = math.hypot(dx, dy)
            target_pitch = math.degrees(math.atan2(dz, horiz_dist))
            target_pitch = max(-60, min(60, target_pitch))
            return True, target_pitch
    return False, None
    魚群モード専用の自律モード判定

    # if closest:
    #     # 観客への方向を計算
    #     dx = closest.x - agent.x
    #     dy = closest.y - agent.y
    #     target_yaw = math.degrees(math.atan2(dy, dx))
        
    #     # 現在の向きと目標方向の差
    #     yaw_diff = abs(((target_yaw - agent.yaw + 540) % 360) - 180)
        
    #     # 魚群モード：1.5m～4.0mの範囲で、かつ正面を向いている場合のみ自律モード
    #     if 1.5 <= min_dist <= 4.0 and yaw_diff < 30:
    #         # 観客の高さを考慮したpitch計算
    #         dz = closest.height - agent.z
    #         horiz_dist = math.hypot(dx, dy)
    #         target_pitch = math.degrees(math.atan2(dz, horiz_dist))
    #         target_pitch = max(-60, min(60, target_pitch))
            
    #         agent.autonomous_mode = True
    #         agent.target_pitch = target_pitch
    #     else:
    #         agent.autonomous_mode = False
    #         agent.target_pitch = None
    # else:
    #     agent.autonomous_mode = False
    #     agent.target_pitch = None


def apply_sound_reaction():
    """
    ― 音源 (ss) 受信から一定時間、全エージェントが音源方向へ
      ゆっくり首を振り（SOUND_TURN_TIME 秒でほぼ到達）、
      ピーク維持後はフェードアウトして元の動きへ戻る。
    """
    if last_sound_coords is None:
        return

    elapsed = sim_time - last_sound_time
    total   = SOUND_REACT_TIME + SOUND_REACT_DECAY
    if elapsed > total:
        return  # 反応終了

    # --- フェード係数 k: 1 → 0 へ線形 ---------------------------
    if elapsed <= SOUND_REACT_TIME:
        k_fade = 1.0
    else:
        k_fade = 1.0 - (elapsed - SOUND_REACT_TIME) / SOUND_REACT_DECAY

    sx, sy = last_sound_coords
    for ag in agents:
        # 目標方向
        dx, dy = sx - ag.x, sy - ag.y
        dz     = 0.0 - ag.z
        tgt_yaw   = math.degrees(math.atan2(dy, dx))
        tgt_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
        tgt_pitch = max(-60, min(60, tgt_pitch))

        # 現在との差 (±180° 正規化)
        dyaw = ((tgt_yaw - ag.yaw + 540) % 360) - 180
        dpit = tgt_pitch - ag.pitch

        # --- “0.5 秒で追いつく” 回転ステップ --------------------
        step = min(1.0, dt / SOUND_TURN_TIME)   # dt はグローバルで 1/20 (=0.05)

        ag.yaw   += dyaw * step * k_fade        # フェードも掛ける
        ag.pitch += dpit * step * k_fade

        # 仕上げ：ジオメトリ更新
        update_geometry(ag)

def clamp(v, lo, hi):        # ★ 追加 ★
    return max(lo, min(hi, v))

def send_robot_data(agent):
    """
    agent: 各エージェントオブジェクト
    - node_id: int
    - z, pitch, yaw: float
    - current_color.x/y/z: 0.0–1.0
    """
    # ---- MQTT 出力 ----
    # 位置・向き
    z_m = max(minZ, min(maxZ, agent.z)) - robot_z_offset_m   # robot_z_offset_m: ファーム側の天井高前提の差分
    # シムの yaw (0=手前, 反時計回り) → ファームのコンパス方位 (0=北, 時計回り)。
    # 手前の方位 = 奥 + 180。回転の向きが逆なので符号を反転させる。
    yaw_deg = (venue_back_bearing_deg + 180.0 - agent.yaw) % 360.0  # 0–360
    # Pitch: 向き合うモード（autonomous_mode=True）なら90度を送信
    if agent.autonomous_mode:
        pitch_deg = 90.0
    else:
        pitch_deg = max(-60.0, min(60.0, agent.pitch))

    mm = int(max(0.0, z_m) * 1000 + 0.5)  # 0–2800 (コモネ) / 0–4300 (NMW) → uint16_t
    pitchC = int(pitch_deg * 100 + 0.5)  # -6000〜+6000 or 9000 → int16_t
    yawC = int(yaw_deg * 100 + 0.5)  # 0–35999 → uint16_t

    # パック (6 B)
    payload_pos = struct.pack("<HhH", mm, pitchC, yawC)
    mqtt_client.publish(f"ps/{agent.node_id}", payload_pos)

    # 色は従来どおり
    if idle_dither and mode_menu.selected == "待機モード":
        # 時間ディザ: 毎フレーム端数を確率で切り上げ、平均で 256段より細かい明るさを出す
        # RGB に同じ乱数を使う (別々だと一瞬だけ色味がずれてチラつく)
        _d = random.random()
        r = min(255, int(agent.current_color.x * 255 + _d))
        g = min(255, int(agent.current_color.y * 255 + _d))
        b = min(255, int(agent.current_color.z * 255 + _d))
    else:
        r = int(agent.current_color.x * 255)
        g = int(agent.current_color.y * 255)
        b = int(agent.current_color.z * 255)
    mqtt_client.publish(f"cl/{agent.node_id}", bytes([r, g, b]))

    # ダウンライト
    dl = int(agent.downlight_brightness * 255)
    mqtt_client.publish(f"dl/{agent.node_id}", bytes([dl]))

    # 自律モードフラグ（向き合うモード用）
    at = 1 if agent.autonomous_mode else 0
    mqtt_client.publish(f"at/{agent.node_id}", bytes([at]))


# def send_robot_data(agent):
#     """
#     agent: 各エージェントオブジェクト
#     - node_id: int
#     - z, pitch, yaw: float
#     - current_color.x/y/z: 0.0–1.0
#     """
#     # ---- MQTT 出力 ----
#     # 位置・向き
#     # ─ ① スケール＆クリップ ──────────────────────────
#     z_m       = max(minZ, min(maxZ, agent.z))
#     pitch_deg = max(-60.0, min(60.0, agent.pitch))
#     yaw_deg   = (agent.yaw % 360.0 + 360.0) % 360.0      # 0–360

#     mm     = int(z_m * 1000 + 0.5)          # 0–2800 → uint16_t
#     pitchC = int(pitch_deg * 100 + 0.5)     # -6000〜+6000 → int16_t
#     yawC   = int(yaw_deg   * 100 + 0.5)     # 0–35999 → uint16_t

#     # ─ ② パック (6 B) ────────────────────────────────
#     payload_pos = struct.pack("<HhH", mm, pitchC, yawC)
#     mqtt_client.publish(f"ps/{agent.node_id}", payload_pos)

#     # ─ ③ 色は従来どおり 1 バイト ×3 ────────────────
#     r = int(agent.current_color.x * 255)
#     g = int(agent.current_color.y * 255)
#     b = int(agent.current_color.z * 255)
#     mqtt_client.publish(f"cl/{agent.node_id}", bytes([r, g, b]))
#     # mqtt_client.publish(f"dl/{agent.node_id}", bytes([int(round((r+g+b)/3))]))

#     # ─ ④ ダウンライト送信（新規追加）────────────────
#     dl = int(agent.downlight_brightness * 255)
#     mqtt_client.publish(f"dl/{agent.node_id}", bytes([dl]))

    # ---- OSC 出力 ----
    # SuperCollider の OSCFunc('/robot') に合わせて、
    # [id, r, g, b, angle, height]
    # angle は 0–360deg のまま、height は 0.0–1.0 正規化済みと仮定
    # osc_client.send_message(
    #     "/robot",
    #     [agent.node_id,
    #      agent.current_color.x,s
    #      agent.current_color.y,
    #      agent.current_color.z,
    #      agent.yaw,
    #      (agent.z - minZ) / (maxZ - minZ)]
    # )

# 1) 送信用キューを用意
send_queue = queue.Queue()

# 2) ネットワークワーカーを起動
def network_worker():
    while True:
        agent = send_queue.get()  # エージェントオブジェクトを受け取る
        try:
            send_robot_data(agent)
        except Exception as e:
            print(f"[network_worker] 送信エラー for agent {agent.node_id}: {e}")
        finally:
            send_queue.task_done()

threading.Thread(target=network_worker, daemon=True).start()
    
def send_group_stats(agents, minZ, maxZ):
    """
    各グループの平均高さ (0.0–1.0 正規化) に加えて
    groupA の平均 X/Y 座標も送信する。
    """
    def norm_height(h):
        return (h - minZ) / (maxZ - minZ) if maxZ != minZ else 0.5

    # グループごとに集める
    groupA = [ag for ag in agents if ag.group == "A"]
    groupB = [ag for ag in agents if ag.group == "B"]

    # 高さの送信
    if groupA:
        avg_z_A = sum(ag.z for ag in groupA) / len(groupA)
        osc_client_max.send_message('/groupA_height', norm_height(avg_z_A))
    if groupB:
        avg_z_B = sum(ag.z for ag in groupB) / len(groupB)
        osc_client_max.send_message('/groupB_height', norm_height(avg_z_B))

    # groupA の X/Y も送る
    if groupA:
        avg_x_A = sum(ag.x for ag in groupA) / len(groupA)
        avg_y_A = sum(ag.y for ag in groupA) / len(groupA)
        _ax, _ay = audio_xy(avg_x_A, avg_y_A)
        osc_client_max.send_message('/groupA_x', _ax)
        osc_client_max.send_message('/groupA_y', _ay)


def process_manual_commands():
    """
    改良版：MaxMSPからのOSCパラメータを即座に反映
    """
    global manual_commands, manual_global  # ← これが重要！
    
    # OSCからパラメータを取得
    target_id = int(params.get("manual_target", 0))
    z_cmd = params.get("manual_z", None)
    yaw_cmd = params.get("manual_yaw", None)
    pitch_cmd = params.get("manual_pitch", None)
    r_cmd = params.get("manual_r", None)
    g_cmd = params.get("manual_g", None)
    b_cmd = params.get("manual_b", None)
    dl_cmd = params.get("manual_dl", None)  # ← 追加
    
    # 値の変化を検出するための初期化
    if not hasattr(process_manual_commands, 'last_values'):
        process_manual_commands.last_values = {}
        process_manual_commands.last_target = -1
    
    # ターゲットが変わったかチェック
    target_changed = (target_id != process_manual_commands.last_target)
    if target_changed:
        print(f"[Manual] Target changed: {process_manual_commands.last_target} → {target_id}")
        process_manual_commands.last_target = target_id
    
    # 現在の値をまとめる
    current_values = {
        'z': z_cmd, 'yaw': yaw_cmd, 'pitch': pitch_cmd,
        'r': r_cmd, 'g': g_cmd, 'b': b_cmd,
        'dl': dl_cmd  # ← 追加
    }
    
    # 値が変化したかチェック
    value_changed = False
    for key, val in current_values.items():
        if val is not None:
            last_val = process_manual_commands.last_values.get(f"{target_id}_{key}")
            if last_val != val:
                value_changed = True
                process_manual_commands.last_values[f"{target_id}_{key}"] = val
    
    # コマンドオブジェクトを構築
    command = {}
    
    # 位置・姿勢のコマンド
    if z_cmd is not None:
        # UI.maxpat のスライダーはコモネ/ファーム基準 (0〜2.8)。実寸へはオフセットを足す
        # (fu: +0 で従来どおり、nmw: +1.5)。送信時に send_robot_data が同じ分を引き戻す
        command["z"] = max(minZ, min(maxZ, float(z_cmd) + robot_z_offset_m))
    if yaw_cmd is not None:
        command["yaw"] = (float(yaw_cmd) % 360.0 + 360.0) % 360.0
    if pitch_cmd is not None:
        command["pitch"] = max(-60.0, min(60.0, float(pitch_cmd)))
    
    # 色のコマンド
    if r_cmd is not None:
        command["r"] = max(0.0, min(1.0, float(r_cmd)))
    if g_cmd is not None:
        command["g"] = max(0.0, min(1.0, float(g_cmd)))
    if b_cmd is not None:
        command["b"] = max(0.0, min(1.0, float(b_cmd)))
    if dl_cmd is not None:
        command["dl"] = max(0.0, min(1.0, float(dl_cmd)))

    # コマンドがある場合のみ処理
    if command:
        if target_id == 0:
            # 全体制御 - グローバル変数を更新
            manual_global.update(command)  # ← 代入ではなくupdate()を使用
            if value_changed:
                print(f"[Manual] Global command: {command}")
        else:
            # 個別制御
            manual_commands[target_id] = command.copy()
            if value_changed:
                print(f"[Manual] ID {target_id} command: {command}")
                # デバッグ：コマンドが設定されたことを確認
                print(f"[Manual] manual_commands now contains: {list(manual_commands.keys())}")


def apply_manual_mode():
    """
    マニュアルモードでの各エージェントの制御（デバッグ強化版）
    """
    global manual_commands, manual_global
    
    target_id = int(params.get("manual_target", 0))
    
    # 一度だけデバッグ情報を表示
    if not hasattr(apply_manual_mode, 'debug_done'):
        print(f"\n[Debug] Total agents: {len(agents)}")
        print(f"[Debug] Agent node_ids: {[ag.node_id for ag in agents[:10]]}...")
        print(f"[Debug] Current target_id: {target_id}")
        print(f"[Debug] manual_commands keys: {list(manual_commands.keys())}")
        apply_manual_mode.debug_done = True
    
    # 適用されたエージェントの数をカウント
    applied_count = 0
    
    for ag in agents:
        cmd = None
        
        # 制御コマンドの選択
        if target_id == 0:
            # 全体制御モード
            if manual_global:
                cmd = manual_global
        else:
            # 個別制御モード
            if ag.node_id == target_id and target_id in manual_commands:
                cmd = manual_commands[target_id]
                applied_count += 1
                # 初回適用時のみデバッグ出力
                if not hasattr(ag, '_manual_debug_printed'):
                    print(f"[Manual] Found matching agent: node_id={ag.node_id}, applying command: {cmd}")
                    ag._manual_debug_printed = True
        
        if cmd:
            # 位置・姿勢の更新（スムーズなイージング）
            ease_factor = 0.1
            
            if "z" in cmd:
                ag.z += (cmd["z"] - ag.z) * ease_factor
            
            if "yaw" in cmd:
                dyaw = ((cmd["yaw"] - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * ease_factor
            
            if "pitch" in cmd:
                ag.pitch += (cmd["pitch"] - ag.pitch) * ease_factor
            
            # 色の更新
            if "r" in cmd and "g" in cmd and "b" in cmd:
                target_color = vector(cmd["r"], cmd["g"], cmd["b"])
                ag.current_color += (target_color - ag.current_color) * ease_factor
            
            # ダウンライトの更新（追加）
            if "dl" in cmd:
                ag.target_downlight = cmd["dl"]
                ag.downlight_brightness += (ag.target_downlight - ag.downlight_brightness) * ease_factor
            
            # ジオメトリの更新
            ax = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            ag.body.pos = ctr - ax/2
            ag.body.axis = ax
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            
            # LEDの更新
            u = ax.norm()
            for ld3, ld2, off in ag.leds:
                ld3.pos = ctr + u * (agent_length * off)
                ld2.pos = vector(ag.x + u.x * (agent_length * off),
                               ag.y + u.y * (agent_length * off), 0)
                ld3.color = ld2.color = ag.current_color
            
            # 本体の色も更新
            ag.body.color = ag.current_color

            # MQTT送信はメインループで一括処理されるため、ここでは不要
            # send_queue.put(ag)
    
    # デバッグ：個別制御時に適用されたエージェント数を表示
    if target_id > 0 and applied_count == 0 and random.random() < 0.05:  # 5%の確率で
        print(f"[Warning] No agent found with node_id={target_id}")
        print(f"[Warning] Available node_ids: {sorted([ag.node_id for ag in agents])}")

# より汎用的な彩度調整関数（追加推奨）
def reduce_saturation(color, factor=0.5):
    """
    RGB色の彩度を指定した係数で削減する
    color: vector(r, g, b) - 0.0-1.0の範囲
    factor: 彩度の係数（0.0-1.0、0.5で半分）
    """
    # RGB to HSV変換
    r, g, b = color.x, color.y, color.z
    max_val = max(r, g, b)
    min_val = min(r, g, b)
    
    # 明度（Value）
    v = max_val
    
    # 彩度（Saturation）
    if max_val == 0:
        s = 0
    else:
        s = (max_val - min_val) / max_val
    
    # 色相（Hue）
    if max_val == min_val:
        h = 0
    elif max_val == r:
        h = (60 * ((g - b) / (max_val - min_val)) + 360) % 360
    elif max_val == g:
        h = (60 * ((b - r) / (max_val - min_val)) + 120) % 360
    else:
        h = (60 * ((r - g) / (max_val - min_val)) + 240) % 360
    
    # 彩度を調整
    s_new = s * factor
    
    # HSV to RGB変換
    import colorsys
    r_new, g_new, b_new = colorsys.hsv_to_rgb(h/360, s_new, v)
    
    return vector(r_new, g_new, b_new)

# ========================================================
# メインループ
# ========================================================

print(">>> [main] about to call start_osc_listener()")
start_osc_listener(ip="0.0.0.0", port=8000)
print(">>> [main] returned from start_osc_listener()")

# mqtt起動: venue優先→ローカルにフォールバック(どちらも無ければセンサー無しで続行)
client = None
for _h in (["192.168.1.2", "localhost"] if place == "venue" else ["localhost"]):
    try:
        client = start(broker_host=_h, broker_port=1883)
        print(f"[mqtt_listener] connected to {_h}")
        break
    except OSError as _e:
        print(f"[mqtt_listener] {_h} に接続できず: {_e}")
if client is None:
    print("[mqtt_listener] ブローカーなしで続行(センサー入力なし)")


sim_time = noise_time = 0.0
# 鑑賞者presence: "ca"(観客座標)に人がいれば更新。専用トピックができたら下のMQTTループに追加
presence_last_seen = -1e9
presence_state = False
presence_last_sent = -1e9
angle = cameraAngle   # 3Dカメラ方位 (rotationSpeed=0 なら固定)
dt = 1/20
# 生存ノードから初期Group Aを選択（起動直後はheartbeat未着のためfallback）
_alive_init = [i for i, ag in enumerate(agents) if is_node_alive(ag.node_id)]
if not _alive_init:
    _alive_init = list(range(len(agents)))
current_groupA_idx = random.choice(_alive_init)
prev_z_diff       = None
epsilon           = 0.05   # 高さ差トリガーの許容幅
# ─── イージング速度 ───────────────────────────────
ease_speed = 1.0   # 大きいほど速く追従（0.0～10.0 くらいが調整幅の目安）
ease_color_speed = 1.0   # 1秒でどれだけ追いつくか（大きいほど速い）




while True:
    rate(20)
    if params["pause"] == 1.0:
        continue        # 一時停止中はループ先頭に戻る
    sim_time   += dt
    noise_time += noiseSpeed
    angle      += rotationSpeed
    _plane_w = plane_rot_speed * plane_rot_speed_scale
    if plane_spread_amp > 0.0:   # 面の高低差の半分 × 角速度 = 各筒の上下速度ピーク ≤ ウィンチ最大速度
        _plane_w = min(_plane_w, winch_max_speed_mps / plane_spread_amp)
    plane_angle += _plane_w * dt   # ← 平面回転角を更新（連続回転）

    # MaxからのOSCメッセージを更新
    separationFactor     = params["separation"]
    cohesionFactor       = params["cohesion"]
    noiseScale           = params["noise_scale"]
    waveScale            = params["wave_scale"]
    waveStrength         = params["wave_strength"]
    noiseSpeed           = params["noise_speed"]
    led_amp              = params["led_amplitude"]
    base_hue             = params["hue_offset"]
    hue_span             = params["hue_span"]
    target_sine_amp      = params["sine_amplitude"]
    target_sine_freq     = params["sine_frequency"]
    color_speed          = params["color_speed"]
    # tilt_angle_deg       = params["tilt_angle_deg"]
    plane_rot_speed      = params["rotation_speed"]
    plane_height         = vz(params["plane_height"])
    audience_count       = int(params["audience_count"])
    audience_speed_amp   = params["audience_movement"]
    detect_radius        = params["detect_radius"]
    oni_empty_radius     = params["empty_radius"]
    raw_index            = params["menu"]
    paused               = bool(params["pause"])
    # 既存の OSC → 変数割当ブロックに追記
    fish_align_factor = params["fish_align"]
    fish_sep_dist     = params["fish_sep"]
    fish_coh_factor   = params["fish_coh"]
    fin_osc_amp_deg   = params["fin_amp"]
    fin_osc_freq_hz   = params["fin_freq"]
    # 魚群
    base_height_without_person = params["base_height_without_person"]
    # シマー
    rare_prob = params["rare_prob"]
    rare_factor = params["rare_factor"]
    # 回る天井
    tilt_angle_deg = params["tilt_angle_deg"]
    plane_height = vz(params["plane_height"])
    # 天上天下モード
    min_height = params["min_height"]
    center_z = params["center_z"]
    # デバッグ用：マニュアルモードのパラメータを確認（オプション）
    if mode_menu.selected == "マニュアルモード" and random.random() < 0.01:  # 1%の確率で
        manual_target = int(params.get("manual_target", 0))
        manual_z = params.get("manual_z", None)
        print(f"[Debug] Manual params: target={manual_target}, z={manual_z}")
    

    # 必ず整数化
    try:
        menu_index = int(raw_index)
    except (ValueError, TypeError):
        print(f"Invalid menu index received: {raw_index}")
        menu_index = 0

    # OSC から受け取った menu インデックスを反映。
    # 陣取り↔縮む部屋まわりはマニュアルモードを挟まない (2026-11-03):
    # autoplay は切替時に /menu 0 を3秒挟むが、陣取り→縮む部屋は位置を流用し、
    # 縮む部屋→次シーンは拡散の余韻からそのままグラデーションさせたいので、
    # これらのシーン中に来た menu 0 は4秒保留し、続く本命シーンへ直接切り替える
    if menu_index != mode_menu.index:
        if menu_index == 0 and mode_menu.selected in ("陣取りモード", "縮む部屋", "待機モード"):
            if not hasattr(mode_menu, 'menu0_hold_until'):
                mode_menu.menu0_hold_until = sim_time + 4.0
            if sim_time >= mode_menu.menu0_hold_until:
                del mode_menu.menu0_hold_until   # 本当にマニュアルへ行きたいらしい
                mode_menu.index = 0
                on_mode_select(mode_menu)
        else:
            if hasattr(mode_menu, 'menu0_hold_until'):
                del mode_menu.menu0_hold_until
                print(f"[menu] マニュアルを挟まず直接切替 → index {menu_index}")
            mode_menu.index = menu_index      # ドロップダウンの選択を切り替え
            on_mode_select(mode_menu)         # 必要なら切り替え処理を手動呼び出し


    # ★★★ MQTT 受信処理を追加 ★★★
    for msg in fetch_messages():
        if msg["topic"] == "ca":
            handle_audience(msg["coords"])
            if msg["coords"]:
                presence_last_seen = sim_time   # 人を検出 → 待機解除のトリガー
        elif msg["topic"] == "ca2":
            # RealSense送信側のv2 (ID付き)。presence判定には今から使う。
            # 演出へのID対応(並び順→idキー化・caの購読外し)は受信側4点作業として
            # v2本切替のタイミングで実施する (realsense-mqtt-prompt-final.md 参照)
            if msg["coords"]:
                presence_last_seen = sim_time
        elif msg["topic"] == "ss":
            # ← ここでグローバルに記録
            last_sound_coords = msg["coords"]
            last_sound_time   = sim_time

    # ─── Audience の再生成チェック ───────────────────
    # ※ センサーモード中は人数をいじらない
    if (not sensor_mode) and (len(audiences) != audience_count):
        # ① 既存のオブジェクトを完全に消去
        for person in audiences:
            if hasattr(person, "body"):
                person.body.visible  = False
                person.head.visible  = False
                person.dot2d.visible = False
                # 参照を切ってガベージコレクト
                del person.body, person.head, person.dot2d
        audiences.clear()

        # ② 新しい人数分だけ生成（ランダム歩行用）
        x_range = (centerX - aud_span_x/2, centerX + aud_span_x/2)
        y_range = (centerY - aud_span_y/2, centerY + aud_span_y/2)
        audiences = [
            Audience(
                scene3d, scene2d, x_range, y_range,
                height=random.uniform(1.5, 1.8),   # 身長
                radius=0.15,
                speed=random.uniform(0.5, 1.5)     # 速度 0.5〜1.5 m/s
            )
            for _ in range(audience_count)
        ]

    # ─── Audience の動作更新 ─────────────────────────
    if sensor_mode:
        # センサーモードでは自動移動させない
        pass
    else:
        # 既存のランダム移動シミュレーション
        for person in audiences:
            person.update(dt)

    # ─── 人検出でターゲット向きだけ計算 ────────────────────
    for ag in agents:
        # (1) まず毎フレーム必ず両方をクリア
        ag.target_yaw   = None
        ag.target_pitch = None

        closest = None
        md = detect_radius
        for p in audiences:
            d = math.hypot(p.x - ag.x, p.y - ag.y)
            if d < md:
                md = d
                closest = p

        if closest:
            dx, dy = closest.x - ag.x, closest.y - ag.y
            dz = closest.height - ag.z
            # (2) 見つかったら両方に値をセット
            ag.target_yaw   = math.degrees(math.atan2(dy, dx))
            ag.target_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
        # else 部分は不要です（上でクリア済み）


###回る天井モード--------------------------------------------------------------------   
    if mode_menu.selected == "回る天井":
        # ========================================================
        # 回る天井モードの初期化とトランジション
        # ========================================================
        detect_radius = detect_radius_mawaru  # デフォルト値

        # モード切り替え検出
        if not hasattr(mode_menu, 'ceiling_mode_initialized') or not mode_menu.ceiling_mode_initialized:
            print(f"[回る天井モード] 初期化開始")
            mode_menu.ceiling_mode_initialized = True
            mode_menu.ceiling_transition_start = sim_time
            mode_menu.ceiling_transition_duration = 2.0  # 2秒のトランジション

            # 平面の初期角度を設定（現在の状態から開始）
            if not hasattr(mode_menu, 'plane_angle_saved'):
                mode_menu.plane_angle_saved = plane_angle

            # 自転ステップ回転を初期化（グローバル）
            step_yaw_state = "waiting"
            step_yaw_next_time = sim_time + random.uniform(step_yaw_interval_min, step_yaw_interval_max)
            step_yaw_delta = 0.0
            for ag in agents:
                ag.step_yaw_target = ag.yaw
            print(f"[自転ステップ] 初期化完了")
            
            # ★影の波パラメータの初期化
            mode_menu.shadow_waves = []  # 影の波のリスト
            mode_menu.next_shadow_time = sim_time + random.uniform(3.0, 8.0)  # 次の影発生時刻
            
            # 各エージェントの開始状態を保存
            for ag in agents:
                ag.ceiling_start_z = ag.z
                ag.ceiling_start_yaw = ag.yaw
                ag.ceiling_start_pitch = ag.pitch
                ag.ceiling_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                
                # 自律モードの状態も保存
                ag.ceiling_start_autonomous = getattr(ag, 'autonomous_mode', False)
                
                # 影エフェクト用の初期化
                ag.shadow_factor = 0.0
                
                print(f"  Agent {ag.node_id}: z={ag.ceiling_start_z:.2f}, "
                      f"yaw={ag.ceiling_start_yaw:.1f}, pitch={ag.ceiling_start_pitch:.1f}")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "回る天井":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.tenge_initialized = False
        
        # トランジション進行度を計算
        transition_elapsed = sim_time - getattr(mode_menu, 'ceiling_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'ceiling_transition_duration', 2.0))
        
        # イージング関数（easeInOutCubic）
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress * transition_progress * transition_progress
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        
        # トランジション中かどうか
        in_transition = transition_progress < 1.0
        
        # ★影の波の生成と更新（トランジション完了後のみ）
        if not in_transition:
            # 新しい影の波を生成
            if sim_time >= mode_menu.next_shadow_time:
                # 影の波の開始位置と方向を決定
                edge_choice = random.choice(['left', 'right', 'top', 'bottom'])
                if edge_choice == 'left':
                    start_x = centerX - 10
                    start_y = centerY + random.uniform(-5, 5)
                    direction = vector(1, random.uniform(-0.3, 0.3), 0).norm()
                elif edge_choice == 'right':
                    start_x = centerX + 10
                    start_y = centerY + random.uniform(-5, 5)
                    direction = vector(-1, random.uniform(-0.3, 0.3), 0).norm()
                elif edge_choice == 'top':
                    start_x = centerX + random.uniform(-5, 5)
                    start_y = centerY + 10
                    direction = vector(random.uniform(-0.3, 0.3), -1, 0).norm()
                else:  # bottom
                    start_x = centerX + random.uniform(-5, 5)
                    start_y = centerY - 10
                    direction = vector(random.uniform(-0.3, 0.3), 1, 0).norm()
                
                shadow_wave = {
                    'start_pos': vector(start_x, start_y, 0),
                    'direction': direction,
                    'speed': random.uniform(5.0, 10.0), # was  (1.5, 3.0)
                    'width': random.uniform(3.0, 10.0),
                    'intensity': random.uniform(0.5, 1.0),  # 強度を上げる(0.5, 0.8),  # 強度を上げる
                    'start_time': sim_time,
                    'duration': 15.0  # 15秒で消える
                }
                mode_menu.shadow_waves.append(shadow_wave)
                
                # 次の影の発生時刻
                mode_menu.next_shadow_time = sim_time + random.uniform(0.5, 3.0)
                print(f"[影の波] 発生 from {edge_choice}, intensity={shadow_wave['intensity']:.2f}, "
                      f"width={shadow_wave['width']:.1f}, speed={shadow_wave['speed']:.1f}")
            
            # 古い影の波を削除
            mode_menu.shadow_waves = [w for w in mode_menu.shadow_waves 
                                     if sim_time - w['start_time'] < w['duration']]
        
        # ========================================================
        # 傾斜面の計算
        # ========================================================
        # 1) 傾斜面の法線ベクトル
        a = radians(tilt_angle_deg)
        n0 = vector(0, -sin(a), cos(a))
        ca, sa = cos(plane_angle), sin(plane_angle)
        normal = vector(n0.x*ca - n0.y*sa,
                        n0.x*sa + n0.y*ca,
                        n0.z).norm()

        # 2) 面の高低差と中心高さを「回転角に依存しない」解析値で決める
        #    (格子の実測 max/min を使うと角のロボットの出入りで脈動し、回転がカクつく)
        #    傾き a の面: 中心からの距離 r の点の高低差 = tan(a)*r。ヘッドスペースに合わせて vdz で拡大。
        plane_slope = vdz(math.tan(a))                     # 1 m あたりの高低差
        plane_amp = plane_slope * agent_max_r              # 一番遠いロボットでの高低差 (= 面の振幅)
        plane_center = plane_height
        plane_k = 1.0
        if plane_keep_below_top:
            # 面全体を [plane_min_z, maxZ] に収める (NMW): 振幅が帯より大きければ縮め、中心を帯の中に寄せる。
            # どちらも傾き・UI 高さだけで決まる定数なので回転は滑らかなまま
            lo, hi = plane_min_z, maxZ
            if plane_amp > (hi - lo) / 2.0:
                plane_k = (hi - lo) / 2.0 / plane_amp
                plane_amp = (hi - lo) / 2.0
            plane_center = min(hi - plane_amp, max(lo + plane_amp, plane_center))
        plane_spread_amp = plane_amp                       # 角速度の制限 (ウィンチ速度) に使う

        # 3) 平面上 Z のリスト (面の向き = normal の水平成分方向へ下がる)
        plane_zs = []
        for ag in agents:
            dx, dy = ag.x - centerX, ag.y - centerY
            z_p = plane_center - plane_k * vdz((normal.x*dx + normal.y*dy) / normal.z)
            plane_zs.append(min(max(minZ, z_p), maxZ))
        minZp, maxZp = min(plane_zs), max(plane_zs)

        # OSCメッセージ送信
        sin_val = math.sin(sim_time)
        cos_val = math.cos(sim_time)
        osc_client_max.send_message('/sin', sin_val)
        osc_client_max.send_message('/cos', cos_val)

        # ========================================================
        # 自転ステップ回転のグローバルタイマー管理
        # ========================================================
        if not in_transition:
            if step_yaw_state == "waiting" and sim_time >= step_yaw_next_time:
                # 全員一斉に回転開始：同じ角度・同じ方向
                delta_deg = random.uniform(step_yaw_angle_min, step_yaw_angle_max)
                direction = random.choice([1, -1])
                step_yaw_delta = delta_deg * direction
                _look = random.choice(audiences) if (presence_state and audiences
                                                     and random.random() < ceiling_look_prob) else None
                for ag in agents:
                    if _look is not None:
                        # 検出中の人の方へ (最短の回り方で)
                        _ty = degrees(math.atan2(_look.y - ag.y, _look.x - ag.x))
                        ag.step_yaw_target = ag.yaw + ((_ty - ag.yaw + 540) % 360) - 180
                    else:
                        ag.step_yaw_target = ag.yaw + step_yaw_delta
                if _look is not None:
                    print(f"[自転ステップ] 人の方へ向く: ({_look.x:.2f}, {_look.y:.2f})")
                step_yaw_speed_dps = random.uniform(step_yaw_speed_base * 0.5, step_yaw_speed_base * 2.0)
                step_yaw_state = "rotating"
                print(f"[自転ステップ] 全員回転開始: {step_yaw_delta:+.1f}° @ {step_yaw_speed_dps:.0f}°/s")
            elif step_yaw_state == "rotating":
                # 全員が到達したか確認
                all_done = True
                for ag in agents:
                    dyaw = ((ag.step_yaw_target - ag.yaw + 540) % 360) - 180
                    if abs(dyaw) > 0.5:
                        all_done = False
                        break
                if all_done:
                    step_yaw_state = "waiting"
                    step_yaw_next_time = sim_time + random.uniform(step_yaw_interval_min, step_yaw_interval_max)
                    print(f"[自転ステップ] 全員到達, 次回まで {step_yaw_next_time - sim_time:.1f}秒")

        # ========================================================
        # 各エージェントごとの処理
        # ========================================================
        for ag, target_z_plane in zip(agents, plane_zs):
            # (A) 高さの処理（トランジション対応）
            if in_transition:
                # トランジション中：開始位置から平面位置へ補間
                ag.z = ag.ceiling_start_z + (target_z_plane - ag.ceiling_start_z) * eased_progress
            else:
                # 通常時：平面に固定
                ag.z = target_z_plane

            # (B) 観客検出（人検出優先）
            closest = None
            md = detect_radius
            for p in audiences:
                d = math.hypot(p.x - ag.x, p.y - ag.y)
                if d < md:
                    md = d
                    closest = p
            
            # (C) ターゲット yaw/pitch 計算
            if closest:
                # 観客がいる場合：観客を向く
                dx, dy = closest.x - ag.x, closest.y - ag.y
                dz = closest.height - ag.z
                target_yaw = degrees(atan2(dy, dx))
                target_pitch = degrees(atan2(dz, hypot(dx, dy)))
                target_pitch = max(-60, min(60, target_pitch))  # クランプ

                # 観客がいる場合は従来通りイージングで追従
                if in_transition:
                    k = min(1.0, ease_speed * dt * eased_progress)
                    ag.pitch = ag.ceiling_start_pitch + (target_pitch - ag.ceiling_start_pitch) * eased_progress
                else:
                    k = min(1.0, ease_speed * dt)
                    dpitch = target_pitch - ag.pitch
                    ag.pitch += dpitch * k
                dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * k
            else:
                # 観客がいない場合：自転ステップ回転

                # pitchは面の傾きに追従。面の高低差は vdz / plane_k で拡大・縮小しているので、
                # UI の傾き角ではなく「実際に筒が並んでいる面」の傾き atan(plane_k*plane_slope) を使う
                # (以前は asin(uphill.z)=UI角のままで、NMW では面より寝た角度になり揃って見えなかった。2026-09-09)
                target_pitch = degrees(math.atan(plane_k * abs(plane_slope)))
                target_pitch = max(-60, min(60, target_pitch))

                if in_transition:
                    k = min(1.0, ease_speed * dt * eased_progress)
                    ag.pitch = ag.ceiling_start_pitch + (target_pitch - ag.ceiling_start_pitch) * eased_progress
                else:
                    k = min(1.0, ease_speed * dt)
                    dpitch = target_pitch - ag.pitch
                    ag.pitch += dpitch * k

                # ── yawのステップ回転（全員同期） ──
                if not hasattr(ag, 'step_yaw_target'):
                    ag.step_yaw_target = ag.yaw

                if in_transition:
                    # トランジション中はまだステップ回転しない
                    pass
                elif step_yaw_state == "rotating":
                    # 90°/sec で目標yawに向けて回転
                    dyaw = ((ag.step_yaw_target - ag.yaw + 540) % 360) - 180
                    max_step = step_yaw_speed_dps * dt
                    if abs(dyaw) <= max_step:
                        ag.yaw = ag.step_yaw_target
                    else:
                        ag.yaw += max_step * (1 if dyaw > 0 else -1)
                else:
                    # waiting中：targetに留まる
                    dyaw = ((ag.step_yaw_target - ag.yaw + 540) % 360) - 180
                    if abs(dyaw) > 0.1:
                        ag.yaw += dyaw * min(1.0, ease_speed * dt)
            
            # actual_pitchを更新（自律モード用の表示値）
            ag.actual_pitch = ag.pitch

            ag.autonomous_mode = False
            ag.update_autonomous_indicator()

            # (F) ジオメトリ更新
            ax = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            
            ag.body.pos = ctr - ax/2
            ag.body.axis = ax
            ag.cable.pos = ctr
            ag.cable.axis = vector(0,0, maxZ - ag.z)
            
            # LEDを筒と一緒に動かす
            u = ax.norm()
            for ld3, ld2, off in ag.leds:
                ld3.pos = ctr + u*(agent_length*off)
                ld2.pos = vector(ag.x + u.x*(agent_length*off),
                                ag.y + u.y*(agent_length*off),
                                0)
            
            # ★影の計算
            shadow_factor = 0.0
            if not in_transition:
                for wave in mode_menu.shadow_waves:
                    # 波の現在位置
                    elapsed = sim_time - wave['start_time']
                    wave_center = wave['start_pos'] + wave['direction'] * wave['speed'] * elapsed
                    
                    # エージェントから波の中心への投影距離
                    to_agent = vector(ag.x - wave_center.x, ag.y - wave_center.y, 0)
                    
                    # 波の進行方向に垂直な距離（波の幅内かチェック）
                    perpendicular_dist = abs(to_agent.cross(wave['direction']).z)
                    
                    # 波の進行方向の距離（フェードイン・アウト用）
                    parallel_dist = to_agent.dot(wave['direction'])
                    
                    if perpendicular_dist < wave['width'] / 2:
                        # 波の中心からの距離でフェード
                        width_fade = 1.0 - (perpendicular_dist / (wave['width'] / 2))
                        
                        # 前後のフェード（魚群モードのキラキラのような有機的な形）
                        if parallel_dist < -1.0:
                            front_fade = 0.0
                        elif parallel_dist < 1.0:
                            # フロントエッジ：急激に立ち上がる
                            front_fade = (parallel_dist + 1.0) / 2.0
                            front_fade = front_fade * front_fade  # 二乗でシャープに
                        elif parallel_dist < 3.0:
                            # 中心部：最大強度
                            front_fade = 1.0
                        elif parallel_dist < 6.0:
                            # バックエッジ：ゆっくりフェードアウト
                            front_fade = 1.0 - (parallel_dist - 3.0) / 3.0
                            front_fade = front_fade * front_fade * front_fade  # 三乗で滑らかに
                        else:
                            front_fade = 0.0
                        
                        # 時間によるフェード（最初と最後）
                        time_fade = 1.0
                        if elapsed < 1.0:
                            time_fade = elapsed
                        elif elapsed > wave['duration'] - 2.0:
                            time_fade = (wave['duration'] - elapsed) / 2.0
                        
                        # 最終的な影の強度
                        wave_shadow = width_fade * front_fade * time_fade * wave['intensity']
                        shadow_factor = max(shadow_factor, wave_shadow)
                        
                        # デバッグ：影が計算されている場合
                        if wave_shadow > 0.1 and ag.node_id % 10 == 0:  # 10個おきにログ
                            print(f"Shadow calc - Agent {ag.node_id}: wave_shadow={wave_shadow:.2f}, "
                                  f"perp_dist={perpendicular_dist:.1f}, para_dist={parallel_dist:.1f}")
            
            # 影のイージング（急激な変化を防ぐ）
            target_shadow = shadow_factor
            current_shadow = getattr(ag, 'shadow_factor', 0.0)
            ag.shadow_factor = current_shadow + (target_shadow - current_shadow) * min(1.0, dt * 3.0)
            
            # (H) 色更新（空の演出バージョン）
            # ★空の色彩サイクル（1日の空の変化）- 1サイクル=2分
            cycle_time = sim_time / ceiling_day_length_s  # 1日の長さは ceiling_day_length_s 秒
            
            # 1サイクルを1日として、0.0-1.0の時間として正規化
            day_time = cycle_time % 1.0
            
            # 高さの比率（端から端への色変化を保持）
            height_ratio = (ag.z - minZp) / (maxZp - minZp) if maxZp != minZp else 0.5
            
            # ★空の色の定義（RGB値）
            def get_sky_color(time_of_day, height_pos):
                """
                空の色を取得
                time_of_day: 0.0-1.0 (0=深夜, 0.25=朝, 0.5=昼, 0.75=夕方)
                height_pos: 0.0-1.0 (高度による色の変化)
                """
                
                # 各時間帯の基本色（RGB値 0.0-1.0）
                colors = {
                    'deep_night': (0.02, 0.05, 0.15),      # 深い夜の青
                    'night': (0.05, 0.1, 0.25),            # 夜の青
                    'pre_dawn': (0.15, 0.2, 0.4),          # 夜明け前
                    'dawn': (0.7, 0.4, 0.3),               # 朝焼け（オレンジ系）
                    'morning': (0.4, 0.7, 0.9),            # 爽やかな朝の青
                    'day': (0.3, 0.6, 1.0),                # 抜けるような青空
                    'deep_ocean': (0.0, 0.1, 0.95),        # ★深海のような深い青（白みなし）
                    'afternoon': (0.25, 0.5, 0.95),        # 午後の青空（深海から通常へ）
                    'evening': (0.8, 0.4, 0.1),            # 夕焼け（青から直接赤系へ）
                    'dusk': (0.2, 0.15, 0.4),              # 薄暮
                }
                
                # 時間による色の補間
                if time_of_day < 0.1:  # 深夜 0.0-0.1
                    t = time_of_day / 0.1
                    base_color = blend_colors(colors['deep_night'], colors['night'], t)
                    
                elif time_of_day < 0.2:  # 夜〜夜明け前 0.1-0.2
                    t = (time_of_day - 0.1) / 0.1
                    base_color = blend_colors(colors['night'], colors['pre_dawn'], t)
                    
                elif time_of_day < 0.25:  # 夜明け前〜朝焼け 0.2-0.25
                    t = (time_of_day - 0.2) / 0.05
                    base_color = blend_colors(colors['pre_dawn'], colors['dawn'], t)
                    
                elif time_of_day < 0.3:  # 朝焼け〜朝 0.25-0.3
                    t = (time_of_day - 0.25) / 0.05
                    base_color = blend_colors(colors['dawn'], colors['morning'], t)
                    
                elif time_of_day < 0.45:  # 朝〜昼 0.3-0.45
                    t = (time_of_day - 0.3) / 0.15
                    base_color = blend_colors(colors['morning'], colors['day'], t)
                    
                elif time_of_day < 0.55:  # 昼〜深海ブルー 0.45-0.55 ★
                    t = (time_of_day - 0.45) / 0.1
                    base_color = blend_colors(colors['day'], colors['deep_ocean'], t)
                    
                elif time_of_day < 0.6:  # 深海ブルー〜午後 0.55-0.6 ★
                    t = (time_of_day - 0.55) / 0.05
                    base_color = blend_colors(colors['deep_ocean'], colors['afternoon'], t)
                    
                elif time_of_day < 0.65:  # 午後〜通常の昼 0.6-0.65 ★
                    t = (time_of_day - 0.6) / 0.05
                    base_color = blend_colors(colors['afternoon'], colors['day'], t)
                    
                elif time_of_day < 0.75:  # 昼〜夕方 0.65-0.75
                    t = (time_of_day - 0.65) / 0.1
                    base_color = blend_colors(colors['day'], colors['evening'], t)
                    
                elif time_of_day < 0.85:  # 夕方〜薄暮 0.75-0.85
                    t = (time_of_day - 0.75) / 0.1
                    base_color = blend_colors(colors['evening'], colors['dusk'], t)
                    
                else:  # 薄暮〜夜 0.85-1.0
                    t = (time_of_day - 0.85) / 0.15
                    base_color = blend_colors(colors['dusk'], colors['deep_night'], t)
                
                # 高度による微調整（地平線は暖色系、天頂は寒色系）
                if 0.2 <= time_of_day <= 0.8:  # 昼間のみ高度効果を適用
                    # 深海ブルーの時間帯は高度効果を弱める
                    if 0.45 <= time_of_day <= 0.6:
                        effect_strength = 0.3  # 効果を30%に弱める
                    else:
                        effect_strength = 1.0
                        
                    # 天頂ほど青く、地平線ほど暖色に
                    horizon_tint = (0.1 * effect_strength, 0.05 * effect_strength, 0.0)
                    zenith_tint = (0.0, 0.0, 0.1 * effect_strength)
                    
                    tint = blend_colors(horizon_tint, zenith_tint, height_pos)
                    base_color = (
                        min(1.0, base_color[0] + tint[0]),
                        min(1.0, base_color[1] + tint[1]),
                        min(1.0, base_color[2] + tint[2])
                    )
                
                return base_color

            def blend_colors(color1, color2, t):
                """2つの色を線形補間"""
                return (
                    color1[0] * (1 - t) + color2[0] * t,
                    color1[1] * (1 - t) + color2[1] * t,
                    color1[2] * (1 - t) + color2[2] * t
                )
            
            # 基本の空の色を取得
            r, g, b = get_sky_color(day_time, height_ratio)

            # ★夕焼けグラデーション（右列ほど赤く染まる）
            if 0.65 <= day_time <= 0.85:
                # 時間による強度（0.65→0, 0.72→ピーク, 0.85→0）
                if day_time < 0.72:
                    sunset_time_t = (day_time - 0.65) / 0.07
                else:
                    sunset_time_t = 1.0 - (day_time - 0.72) / 0.13
                sunset_time_t = max(0.0, min(1.0, sunset_time_t))
                # x座標によるグラデーション（sunset_x_sign 側の端ほど強い: 中心で0, 配置の端で1.0）
                _sa = math.radians(sunset_rot_deg)
                _sdx, _sdy = sunset_x_sign * math.cos(_sa), sunset_x_sign * math.sin(_sa)
                _shalf = abs(_sdx) * (maxX - minX) / 2 + abs(_sdy) * (maxY - minY) / 2
                sunset_x_t = max(0.0, min(1.0, (_sdx * (ag.x - centerX) + _sdy * (ag.y - centerY)) / max(0.1, _shalf)))
                sunset_strength = sunset_time_t * sunset_x_t * 0.9  # 最大90%ブレンド
                # 夕焼け色（暖かいオレンジ〜赤）
                sunset_r, sunset_g, sunset_b = 0.95, 0.25, 0.05
                r = r + (sunset_r - r) * sunset_strength
                g = g + (sunset_g - g) * sunset_strength
                b = b + (sunset_b - b) * sunset_strength

            # ★夜の演出：自然でランダムな星効果
            if 0.0 <= day_time <= 0.2 or 0.85 <= day_time <= 1.0:  # 夜時間帯
                # 各ロボットに対して完全にランダムな星の瞬き
                import random
                import math
                
                # 各ロボットが最後に光った時刻を記録（初期化）
                if not hasattr(ag, 'last_star_time'):
                    ag.last_star_time = -10.0  # 十分に過去の時刻で初期化
                
                # 最後に光ってから一定時間経過していることを確認（同じロボットが連続しないように）
                time_since_last_star = sim_time - ag.last_star_time
                
                if time_since_last_star > 0.3:  # 最低2秒は間隔を空ける
                    # フレームごとにランダムに光るかどうか決定
                    # 全体的な発生頻度を調整（値を小さくするとより頻繁に光る）
                    star_probability = 0.1 # 0.5%の確率で光り始める
                    
                    # node_idとsim_timeを使った擬似ランダム値
                    # 毎フレーム異なる値になるようにする
                    pseudo_random = abs(math.sin(sim_time * 137.5 + ag.node_id * 23.7))
                    frame_random = abs(math.sin(sim_time * 1000.0 + ag.node_id * 100.0))
                    
                    # この瞬間に光るかどうかの判定
                    if frame_random < star_probability:
                        # 光ることが決定したら、光り始めの時刻を記録
                        ag.star_flash_start = sim_time
                        ag.last_star_time = sim_time
                        ag.is_flashing = True
                        # 各星の明るさをランダムに設定
                        ag.star_brightness = random.uniform(0.03, 0.06)
                
                # 光っている最中の処理
                if hasattr(ag, 'is_flashing') and ag.is_flashing:
                    flash_elapsed = sim_time - ag.star_flash_start
                    flash_duration = 0.1  # 0.2秒のフラッシュ
                    
                    if flash_elapsed < flash_duration:
                        # フェードイン・フェードアウトのカーブ
                        if flash_elapsed < flash_duration * 0.3:  # 30%でフェードイン
                            flash_intensity = flash_elapsed / (flash_duration * 0.3)
                        elif flash_elapsed < flash_duration * 0.7:  # 40%維持
                            flash_intensity = 1.0
                        else:  # 30%でフェードアウト
                            flash_intensity = (flash_duration - flash_elapsed) / (flash_duration * 0.3)
                        
                        # スムーズなカーブのためにイージング関数を適用
                        flash_intensity = flash_intensity * flash_intensity * (3.0 - 2.0 * flash_intensity)
                        
                        # 星の明度
                        star_intensity = ag.star_brightness * flash_intensity
                        
                        # 星の色（薄い白〜青白）
                        r += star_intensity
                        g += star_intensity * 0.95
                        b += star_intensity * 1.05
                        
                        # ダウンライトの明度を設定
                        ag.downlight_brightness = star_intensity * 0.7  # ダウンライトは控えめに
                    else:
                        # フラッシュ終了
                        ag.is_flashing = False
                        ag.downlight_brightness = 0.0
                else:
                    ag.downlight_brightness = 0.0
            else:
                # 昼間はダウンライトオフ
                ag.downlight_brightness = 0.0
                # フラッシュ状態もリセット
                if hasattr(ag, 'is_flashing'):
                    ag.is_flashing = False
            
            # 特定IDのOSC送信（空の時間情報も追加）
            if ag.node_id == 1:        
                osc_client_max.send_message('/id1/z', ag.z)
                osc_client_max.send_message('/sky_time', day_time)
            if ag.node_id == 46:
                osc_client_max.send_message('/id46/z', ag.z)
            
            # ★影エフェクトを適用（雲の影）
            if ag.shadow_factor > 0:
                # 時間帯によって影の色合いを変える
                if 0.2 <= day_time <= 0.8:  # 昼間
                    shadow_mult = 1.0 - ag.shadow_factor * 0.7  # 昼間の雲影
                else:  # 夜間
                    shadow_mult = 1.0 - ag.shadow_factor * 0.9  # 夜間はより強く暗く
                
                r *= shadow_mult
                g *= shadow_mult
                b *= shadow_mult
                
                # デバッグ：強い影が発生している場合
                if ag.shadow_factor > 0.3:
                    time_str = "night" if (day_time < 0.2 or day_time > 0.8) else "day"
                    print(f"Agent {ag.node_id}: shadow_factor={ag.shadow_factor:.2f}, "
                          f"mult={shadow_mult:.2f}, time={time_str}")
            
            # 最終的な色をクランプ
            target_color = vector(min(1.0, r), min(1.0, g), min(1.0, b))
            
            # OSCで時間帯情報を送信（演出制御用）
            if ag.node_id == 1:  # 代表として1つだけ送信
                # 時間帯の文字列
                if day_time < 0.2:
                    time_phase = "night"
                elif day_time < 0.3:
                    time_phase = "dawn"
                elif day_time < 0.65:
                    time_phase = "day" 
                elif day_time < 0.85:
                    time_phase = "dusk"
                else:
                    time_phase = "night"
                
                osc_client_max.send_message('/sky_phase', time_phase)
                osc_client_max.send_message('/day_time', day_time)
            
            # トランジション中の色補間
            if in_transition:
                # 開始色から目標色へ補間
                ag.current_color = vector(
                    ag.ceiling_start_color.x + (target_color.x - ag.ceiling_start_color.x) * eased_progress,
                    ag.ceiling_start_color.y + (target_color.y - ag.ceiling_start_color.y) * eased_progress,
                    ag.ceiling_start_color.z + (target_color.z - ag.ceiling_start_color.z) * eased_progress
                )
            else:
                ag.current_color = target_color
            
            # 色を適用
            ag.body.color = ag.current_color
            for ld3, ld2, _ in ag.leds:
                ld3.color = ld2.color = ag.current_color
            
            # (I) MQTT送信
            send_queue.put(ag)

    # ─── 天上天下モード ────────────────────────────────
    elif mode_menu.selected == "天上天下モード":
        # ── Group A の初期色を 1 回だけ用意 ──
        detect_radius = detect_radius_tenge
        if not hasattr(mode_menu, "groupa_color"):
            h_rand = random.random()
            mode_menu.groupa_color = vector(*colorsys.hsv_to_rgb(h_rand, 1.0, 1.0))
            mode_menu.groupa_prev_hue = h_rand  # 前回色相を記録
        # ---------------------------------------

        # ========================================================
        # 天上天下モードの初期化とトランジション
        # ========================================================
        
        # モード切り替え検出
        if not hasattr(mode_menu, 'tenge_initialized') or not mode_menu.tenge_initialized:
            print(f"[天上天下モード] 初期化開始")
            mode_menu.tenge_initialized = True
            mode_menu.tenge_transition_start = sim_time
            mode_menu.tenge_transition_duration = 2.0  # 2秒のトランジション
            
            # 初期パラメータ設定
            mode_menu.tenge_amplitude = 0.20  # 初期振幅
            mode_menu.tenge_speed = tenge_speed_init  # ラジアン/秒
            
            # ★Group B明度管理用の初期化
            mode_menu.groupb_brightness_start_time = sim_time
            mode_menu.groupb_brightness = 0.65  # 初期明度65%から開始
            mode_menu.groupb_brightness_transition_start = sim_time - 1.0  # イージング済み状態で開始
            mode_menu.groupb_prev_brightness = 0.65
            mode_menu.groupb_hue_offset = 0.0      # 0–1 の範囲で回転
            mode_menu.groupb_hue_speed  = 0.001     # rad/s 相当（好みで）  

            # ★バリエーション管理用の初期化（追加）
            mode_menu.crossing_count = 0  # すれ違い回数カウント
            mode_menu.variation_pattern = "normal"  # normal, random, slope
            mode_menu.slope_angle = 0.0  # 傾斜の方向（ラジアン）
            mode_menu.variation_start_time = sim_time
            
            # モード切り替え検出
            if not hasattr(mode_menu, 'last_crossing_phase'):
                mode_menu.last_crossing_phase = 0.0
            
            # 各エージェントの開始状態を保存
            for ag in agents:
                ag.tenge_start_z = ag.z
                ag.tenge_start_yaw = ag.yaw
                ag.tenge_start_pitch = ag.pitch
                ag.tenge_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                
                # 位相の初期化
                ag.tenge_phase = 0.0
                
                # グループをリセット
                ag.group = None
                
                print(f"  Agent {ag.node_id}: z={ag.tenge_start_z:.2f}→2.35(中間), "
                      f"yaw={ag.tenge_start_yaw:.1f}, pitch={ag.tenge_start_pitch:.1f}")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "天上天下モード":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.ceiling_mode_initialized = False
        
        # トランジション進行度を計算
        transition_elapsed = sim_time - getattr(mode_menu, 'tenge_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'tenge_transition_duration', 2.0))
        
        # イージング関数（easeInOutCubic）
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress * transition_progress * transition_progress
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        
        # トランジション中かどうか
        in_transition = transition_progress < 1.0

        # ─────────────────────────────────────────────
        # ★人検出による高さ調整 - パラメータ設定
        # ─────────────────────────────────────────────
        # max_height = 2.2  # 物理的制約により固定
        # min_height = 1.0  # 人がいない場合の最低高さ
        max_height = 2.75 if layout == "iamas" else vz(2.75)  # IAMAS: コモネ上限を実寸で (vz伸長だと3.1まで広がりすぎる)
        min_height = vz(1.85) if layout == "fu" else (1.85 if layout == "iamas" else 2.35)  # 最低高さ (IAMAS: コモネ実寸。-0.4案は降りすぎで撤回 2026-11-12)
        # 振幅は max_height - center_z まで抽選されるので、上下動はちょうど min_height〜max_height を使う
        center_z = (max_height + min_height) / 2  # 中間点を動的に計算
        # 人がいるかどうかを確認
        people_detected = len(audiences) > 0
        detection_radius = 1.5  # ロボットから1.5m以内の人を検出対象とする

        # 各ロボットの1.5m以内に人がいるかどうかを確認
        people_detected = False
        people_in_range_count = 0
        detection_details = []
        
        for ag in agents:
            for p in audiences:
                # XY平面での距離を計算
                distance = math.hypot(p.x - ag.x, p.y - ag.y)
                if distance <= detection_radius:
                    people_detected = True
                    people_in_range_count += 1
                    detection_details.append(f"Robot{ag.node_id}-Person距離:{distance:.2f}m")
                    break  # 一つのロボットで検出されたら次のロボットへ

        # if people_detected:
        #     min_height = 2.1  # 人がいる場合は安全な高さ
        # else:
        #     min_height = 1.1  # 人がいない場合は低い高さまで使用可能
        
        center_z = (max_height + min_height) / 2  # 中間点を動的に計算
        
        print(f"[天上天下モード] 近傍人検出: {people_detected} "
              f"(全体{len(audiences)}人, 1.5m以内{people_in_range_count}組), "
              f"高さ範囲: {min_height:.1f}m - {max_height:.1f}m, 中間点: {center_z:.2f}m")
        if detection_details:
            print(f"  検出詳細: {', '.join(detection_details[:3])}")  # 最大3つまで表示
        
        # # ─────────────────────────────────────────────
        # # パラメータ設定
        # # ─────────────────────────────────────────────
        # # min_height = 2.35  # 最低高さ
        # max_height = 2.7
        # # center_z = 2.525 # 中間点（すれ違いポイント）

        # ─────────────────────────────────────────────
        # 1) 位相を進める（トランジション完了後のみ）
        # ─────────────────────────────────────────────
        if not in_transition:
            for ag in agents:
                ag.tenge_phase += mode_menu.tenge_speed * dt
        else:
            # トランジション中は位相を0に保つ
            for ag in agents:
                ag.tenge_phase = 0.0
        
        # ── Group A デッド検出 → 生存ノードに差し替え ──
        _tenge_alive = get_alive_node_ids()
        if len(_tenge_alive) > 0 and agents[current_groupA_idx].node_id not in _tenge_alive:
            _tenge_cands = [i for i in range(len(agents))
                            if i != current_groupA_idx
                            and agents[i].node_id in _tenge_alive]
            if _tenge_cands:
                current_groupA_idx = random.choice(_tenge_cands)

        # ─────────────────────────────────────────────
        # 2) 高さを計算
        # ─────────────────────────────────────────────
        # 振幅の段階的増加（トランジション後3秒かけて）
        amplitude_ramp_duration = 3.0
        time_since_transition = sim_time - getattr(mode_menu, 'tenge_transition_start', sim_time) - getattr(mode_menu, 'tenge_transition_duration', 2.0)
        
        if in_transition:
            # トランジション中：全員を中間高さに集める
            target_z_a = center_z
            target_z_b = center_z
            current_amplitude = 0.0
        elif time_since_transition < amplitude_ramp_duration:
            # トランジション直後：振幅を徐々に増やす
            ramp_progress = time_since_transition / amplitude_ramp_duration
            current_amplitude = mode_menu.tenge_amplitude * ramp_progress
            
            phase_a = agents[current_groupA_idx].tenge_phase
            target_z_a = center_z + current_amplitude * math.cos(phase_a)
            target_z_b = center_z - current_amplitude * math.cos(phase_a)
        else:
            # 通常時：フル振幅
            phase_a = agents[current_groupA_idx].tenge_phase
            target_z_a = center_z + mode_menu.tenge_amplitude * math.cos(phase_a)
            target_z_b = center_z - mode_menu.tenge_amplitude * math.cos(phase_a)
        
        # ─────────────────────────────────────────────
        # 3) すれ違い検出（トランジション完了後のみ）
        # ─────────────────────────────────────────────
        crossing = False
        if in_transition:
            mode_menu.tenge_prev_phase_mod = None
        else:
            phase_a = agents[current_groupA_idx].tenge_phase
            phase_mod = phase_a % (2 * math.pi)

            # π/2 または 3π/2 を「またいだ」フレームだけ発火 (旧: 1.4<φ<1.7 の窓 → π/2 の 0.17 rad 手前で発火し、
            # cos≠0 のまま Group A 交代+振幅再抽選 → 高さが最大 0.4 m 飛ぶ「ワープ」の原因だった。2026-09-09)
            _prev = getattr(mode_menu, 'tenge_prev_phase_mod', None)
            _snap = None
            if _prev is not None:
                for _target in (math.pi / 2, 3 * math.pi / 2):
                    if _prev < _target <= phase_mod:
                        _snap = _target
            mode_menu.tenge_prev_phase_mod = phase_mod
            if _snap is not None:
                crossing = True
                # 位相を正確に π/2 (3π/2) に揃える → cos=0、全員が中間点にいる状態で切り替えるので高さは連続
                _base = phase_a - phase_mod
                for ag in agents:
                    ag.tenge_phase = _base + _snap
                phase_a = _base + _snap
                mode_menu.tenge_prev_phase_mod = _snap
                mode_menu.last_crossing_phase = phase_a

            if crossing:
                # すれ違い時刻を記録（Group Bの向き制御用）
                mode_menu.last_crossing_time = sim_time

                # すれ違い回数をカウント
                mode_menu.crossing_count = getattr(mode_menu, 'crossing_count', 0) + 1

                # 2-4回に1回バリエーションを発動
                variation_interval = random.randint(2, 4)
                if mode_menu.crossing_count % variation_interval == 0:
                    # パターンをランダムに選択
                    mode_menu.variation_pattern = random.choice(["random", "slope"])
                    mode_menu.variation_start_time = sim_time

                    if mode_menu.variation_pattern == "slope":
                        # 傾斜の方向をランダムに決定
                        mode_menu.slope_angle = random.uniform(0, 2 * math.pi)

                    print(f"バリエーション発動: {mode_menu.variation_pattern}")
                else:
                    mode_menu.variation_pattern = "normal"
                # 新しいGroup Aを選択（生存ノードのみ）
                alive_choices = [i for i in range(len(agents))
                                 if i != current_groupA_idx
                                 and is_node_alive(agents[i].node_id)]
                if not alive_choices:  # fallback
                    alive_choices = [i for i in range(len(agents)) if i != current_groupA_idx]
                current_groupA_idx = random.choice(alive_choices)

                # 波紋の距離計算（★新しい Group A の位置を中心に）
                lead = agents[current_groupA_idx]
                dists = []
                for ag in agents:
                    dists.append(math.hypot(ag.x - lead.x, ag.y - lead.y))
                max_dist = max(dists) if dists else 1.0
                ripple_duration = 2.0  # 波紋が全体に広がる時間
                for i, ag in enumerate(agents):
                    base_delay = (dists[i] / max_dist) * ripple_duration
                    ag.tenge_snap_delay = base_delay * random.uniform(0.75, 1.25)  # ±25%揺らぎ
                    ag.tenge_dip_depth = 1.0 * random.uniform(0.75, 1.0)  # 暗さ -25%揺らぎ
                    ag.tenge_snapped = False
                    # 誰が孤立に戸惑うかを引き直す (半分くらいは動かないまま)
                    ag.tenge_confused = (random.random() < tenge_confused_ratio)
                # osc_client_max.send_message('/trig', 0)
                selected_node_id = agents[current_groupA_idx].node_id
                osc_client_max.send_message('/trig', int(selected_node_id))
                # トランジション中はすぐに反映                
                # ★天上天下モードのパラメータ、振幅と速度をランダムに設定
                # mode_menu.tenge_amplitude = random.uniform(0.05, 0.25)
                mode_menu.tenge_amplitude = random.uniform(0.05, max_height - center_z)
                # 上下速度のピーク (振幅×角速度) がウィンチ最大速度を超えないよう角速度を制限: 大きく振れる時ほどゆっくり
                mode_menu.tenge_speed = min(random.uniform(*tenge_speed_range),
                                            winch_max_speed_mps / max(0.05, mode_menu.tenge_amplitude))
                
                # crossing が True なら新しい Group A が決まった直後
                if crossing or not hasattr(mode_menu, "groupa_color"):
                    # 前回色相から最低 MIN_HUE_SHIFT 離れた色相を選ぶ
                    MIN_HUE_SHIFT = 0.2   # 72° 以上離す
                    prev_h = getattr(mode_menu, 'groupa_prev_hue', -1.0)
                    for _attempt in range(20):
                        h_rand = random.random()
                        # 色相環上の最短距離
                        hue_dist = min(abs(h_rand - prev_h),
                                       1.0 - abs(h_rand - prev_h))
                        if hue_dist >= MIN_HUE_SHIFT:
                            break
                    mode_menu.groupa_prev_hue = h_rand
                    mode_menu.groupa_color = vector(*colorsys.hsv_to_rgb(h_rand, 1.0, 1.0))

                # ★Group B明度をリセット
                mode_menu.groupb_brightness_start_time = sim_time
                mode_menu.groupb_brightness_transition_start = sim_time  # イージング開始時刻
                mode_menu.groupb_prev_brightness = getattr(mode_menu, 'groupb_brightness', 1.0)  # 現在の明度を保存
                # mode_menu.groupb_brightness = 1.0  # この行は削除（イージングで処理）
                
                print(f"すれ違い! 新Group A: {current_groupA_idx} (Node {selected_node_id})")

        # ★Group B明度の計算（100%→50%への減衰）
        if not in_transition:
            # 初期フェード処理（モード開始時の0.5秒）
            initial_fade_duration = 0.5
            time_since_initial_fade = sim_time - getattr(mode_menu, 'groupb_initial_fade_start', sim_time - 10)
            
            if time_since_initial_fade < initial_fade_duration:
                # 初期フェード中：100%から65%へ
                t = time_since_initial_fade / initial_fade_duration
                # easeInOutCubic
                if t < 0.5:
                    ease_t = 4 * t * t * t
                else:
                    ease_t = 1 - pow(-2 * t + 2, 3) / 2
                mode_menu.groupb_brightness = 1.0 - 0.35 * ease_t  # 100%→65%
            else:
                # イージング処理（0.35秒）
                brightness_transition_duration = 0.35
                time_since_brightness_transition = sim_time - getattr(mode_menu, 'groupb_brightness_transition_start', sim_time - 10)
                
                if time_since_brightness_transition < brightness_transition_duration:
                    # イージング中：前の明度から100%へ
                    t = time_since_brightness_transition / brightness_transition_duration
                    # easeOutCubic（素早く立ち上がって緩やかに収束）
                    ease_t = 1 - pow(1 - t, 3)
                    prev_brightness = getattr(mode_menu, 'groupb_prev_brightness', 0.5)
                    mode_menu.groupb_brightness = prev_brightness + (1.0 - prev_brightness) * ease_t
                else:
                    # イージング完了後：100%から50%へ減衰
                    time_since_crossing = sim_time - getattr(mode_menu, 'groupb_brightness_start_time', sim_time)
                    
                    # 次のすれ違いまでの推定時間（π/速度）
                    estimated_crossing_interval = math.pi / mode_menu.tenge_speed
                    
                    # 線形補間で明度を計算（1.0→0.65）— 0.65以下だとLEDで色判別しにくい
                    brightness_progress = min(1.0, time_since_crossing / estimated_crossing_interval)
                    mode_menu.groupb_brightness = 1.0 - 0.35 * brightness_progress  # 100%→65%
        
        # ─────────────────────────────────────────────
        # 4) 各エージェントに高さを設定
        # ─────────────────────────────────────────────
        for idx, ag in enumerate(agents):
            # グループ割り当て
            # ───────── グループ割り当てと色 ──────────
            if idx == current_groupA_idx:        # ===== Group A =====
                new_group   = "A"
                target_color = mode_menu.groupa_color          # ← 生成済みの色をそのまま使用
            else:                                # ===== Group B =====
                new_group   = "B"
                # 1) Group A の現在色 → HSV
                ga_r, ga_g, ga_b = mode_menu.groupa_color.x, mode_menu.groupa_color.y, mode_menu.groupa_color.z
                ga_h, _, _       = colorsys.rgb_to_hsv(ga_r, ga_g, ga_b)

                # 2) 補色 (H+0.5) ＋ ゆっくり回転オフセット
                h = (ga_h + 0.5 + mode_menu.groupb_hue_offset) % 1.0   # ← % 1.0 に修正
                r, g, b = colorsys.hsv_to_rgb(h, 1.0, 1.0)

                # 3) 明度フェードを掛ける
                brightness   = getattr(mode_menu, 'groupb_brightness', 1.0)

                # 4) 波紋ディップ（スナップ時に一瞬暗くなる）
                ripple_dip = 1.0
                if not in_transition:
                    time_since_crossing = sim_time - getattr(mode_menu, 'last_crossing_time', -999)
                    snap_delay = getattr(ag, 'tenge_snap_delay', 0.0)
                    t_since_snap = time_since_crossing - snap_delay
                    if 0.0 <= t_since_snap < 1.2:
                        # 0〜0.3s: 暗くなる、0.3〜1.2s: 戻る（深さは per-agent 揺らぎ）
                        dip_depth = getattr(ag, 'tenge_dip_depth', 1.0)
                        if t_since_snap < 0.3:
                            ripple_dip = 1.0 - dip_depth * (t_since_snap / 0.3)
                        else:
                            recovery = (t_since_snap - 0.3) / 0.9
                            ripple_dip = 1.0 - dip_depth * (1.0 - recovery)

                final_brightness = brightness * ripple_dip
                target_color = vector(r * final_brightness,
                                    g * final_brightness,
                                    b * final_brightness)
 
            # 高さの設定
            if in_transition:
                # トランジション中：開始位置から中間位置へ（全員同じ高さ）
                ag.z = ag.tenge_start_z + (center_z - ag.tenge_start_z) * eased_progress
            else:
                # 通常時：グループに応じた高さ
                if new_group == "A":
                    ag.z = target_z_a
                else:
                    # ag.z = target_z_b
                    # ★Group Bのバリエーション処理
                    variation = getattr(mode_menu, 'variation_pattern', 'normal')
                    phase = ag.tenge_phase
                    
                    if variation == "random":
                        # パターン1: 個別の振幅
                        if not hasattr(ag, 'tenge_amplitude'):
                            ag.tenge_amplitude = random.uniform(0.05, 0.25)
                        
                        # すれ違いポイントでシンクロするように計算
                        individual_amplitude = ag.tenge_amplitude
                        # cosが0になる時（すれ違い時）は全員center_zになる
                        ag.z = center_z - individual_amplitude * math.cos(phase)
                        
                    elif variation == "slope":
                        # パターン2: 傾斜
                        # エージェントの位置から傾斜方向への距離を計算
                        slope_dir_x = math.cos(mode_menu.slope_angle)
                        slope_dir_y = math.sin(mode_menu.slope_angle)
                        
                        # 中心からの符号付き距離
                        dist_from_center = (ag.x - centerX) * slope_dir_x + (ag.y - centerY) * slope_dir_y
                        max_dist = 5.0  # 最大距離（調整可能）
                        normalized_dist = max(-1, min(1, dist_from_center / max_dist))
                        
                        # 距離に応じた振幅（0.05〜0.25）
                        base_amp = 0.15
                        amp_variation = 0.10
                        individual_amplitude = base_amp + amp_variation * normalized_dist
                        
                        # すれ違いポイントでシンクロ
                        ag.z = center_z - individual_amplitude * math.cos(phase)
                        
                    else:  # normal
                        # 通常のGroup B動作
                        ag.z = target_z_b
                        # バリエーション用の個別振幅をリセット
                        if hasattr(ag, 'tenge_amplitude'):
                            delattr(ag, 'tenge_amplitude')
            # 高さの範囲チェック（安全のため）
            ag.z = max(min_height, min(max_height, ag.z))

            # グループ変更の処理
            if new_group != getattr(ag, "group", None):
                ag.prev_color = getattr(ag, "current_color", vector(1, 1, 1))
                if in_transition:
                    # トランジション中は徐々に色を変える
                    ag.target_tenge_color = target_color
                else:
                    ag.current_color = target_color
                ag.group = new_group
            else:
                # グループが変わらない場合でも、Group Bの明度更新
                if ag.group == "B" and not in_transition:
                    ag.current_color = target_color

        # ─────────────────────────────────────────────
        # 5) 向きとジオメトリ
        # ─────────────────────────────────────────────
        
        # 向きとジオメトリ
        for ag in agents:
            # A) Group Aは最も近い観客を探して自律モード
            if ag.group == "A":
                closest = None
                min_dist = float('inf')
                for p in audiences:
                    d = math.hypot(p.x - ag.x, p.y - ag.y)
                    if d < min_dist:
                        min_dist = d
                        closest = p
                
                if closest:
                    dx, dy = closest.x - ag.x, closest.y - ag.y
                    dz = closest.height - ag.z
                    tgt_yaw = math.degrees(math.atan2(dy, dx))
                    tgt_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
                    tgt_pitch = max(-60, min(60, tgt_pitch))
                    
                    ag.autonomous_mode = False
                else:
                    ag.autonomous_mode = False
                    tgt_yaw, tgt_pitch = ag.yaw, ag.pitch
            
            # B) Group Bはリーダーを向く（波紋状に反応）
            else:  # ag.group == "B"
                lead = agents[current_groupA_idx]
                dx, dy = lead.x - ag.x, lead.y - ag.y
                dz = lead.z - ag.z
                base_yaw = math.degrees(math.atan2(dy, dx))   # リーダーを向く方位
                base_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
                # 孤立に戸惑う筒は、リーダーではなく他の誰かを見る。
                # 一定時間ごとに相手を選び直すので、左を見て右を見て、
                # 相手の高さによって見上げたり見下ろしたりする
                if getattr(ag, 'tenge_confused', False):
                    if sim_time >= getattr(ag, 'tenge_gaze_until', -1.0):
                        if random.random() < tenge_confused_leader_p:
                            ag.tenge_gaze_idx = current_groupA_idx
                        else:
                            _gc = [i for i in range(len(agents))
                                   if i != ag.idx and i != current_groupA_idx]
                            ag.tenge_gaze_idx = random.choice(_gc) if _gc else current_groupA_idx
                        ag.tenge_gaze_until = sim_time + random.uniform(*tenge_confused_gaze_s)
                    _gt = agents[getattr(ag, 'tenge_gaze_idx', current_groupA_idx)]
                    _gdx, _gdy, _gdz = _gt.x - ag.x, _gt.y - ag.y, _gt.z - ag.z
                    _gh = math.hypot(_gdx, _gdy)
                    if _gh > 1e-6:
                        base_yaw = math.degrees(math.atan2(_gdy, _gdx))
                        base_pitch = math.degrees(math.atan2(_gdz, _gh))
                tgt_yaw, tgt_pitch = base_yaw, base_pitch

                ag.autonomous_mode = False

            # C) 向きの更新（トランジション対応）
            if in_transition:
                # トランジション中は徐々に動きを開始
                k = min(1.0, ease_speed * dt * eased_progress)
                ag.pitch = ag.tenge_start_pitch + (0 - ag.tenge_start_pitch) * eased_progress
                dyaw = ((tgt_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * k
            elif ag.group == "A":
                # Group A: 従来通りイージング
                k = min(1.0, ease_speed * dt)
                ag.pitch += (tgt_pitch - ag.pitch) * k
                dyaw = ((tgt_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * k
            else:
                # Group B: 波紋状にスナップ（距離に応じた遅延後に一気にセット）
                time_since_crossing = sim_time - getattr(mode_menu, 'last_crossing_time', -999)
                snap_delay = getattr(ag, 'tenge_snap_delay', 0.0)
                already_snapped = getattr(ag, 'tenge_snapped', True)

                if not already_snapped and time_since_crossing >= snap_delay:
                    # 遅延経過：スナップ！
                    ag.yaw = tgt_yaw
                    ag.pitch = tgt_pitch
                    ag.tenge_snapped = True
                elif already_snapped:
                    if getattr(ag, 'tenge_confused', False):
                        # 視線の切り替えは首を回して追う (相手が変わっても瞬間移動しない)
                        _ylim = tenge_confused_yaw_dps * dt
                        _plim = tenge_confused_pitch_dps * dt
                        _dy = ((tgt_yaw - ag.yaw + 540) % 360) - 180
                        ag.yaw = (ag.yaw + max(-_ylim, min(_ylim, _dy))) % 360.0
                        _dp = tgt_pitch - ag.pitch
                        ag.pitch += max(-_plim, min(_plim, _dp))
                    else:
                        # スナップ済み：毎フレーム追従
                        ag.yaw = tgt_yaw
                        ag.pitch = tgt_pitch
                # else: まだ遅延中→向きを保持（何もしない）
            
            # actual_pitchを更新
            ag.actual_pitch = ag.pitch

            # D) 自律モードのビジュアル更新
            ag.update_autonomous_indicator()

            # E) ジオメトリ
            axis = ag.compute_axis() * agent_length
            ctr  = vector(ag.x, ag.y, ag.z)
            ag.body.pos  = ctr - axis/2
            ag.body.axis = axis
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            
            # LEDを筒と一緒に動かす
            u = axis.norm()
            for ld3, ld2, offset in ag.leds:
                ld3.pos = ctr + u * (agent_length * offset)
                ld2.pos = vector(
                    ag.x + u.x * (agent_length * offset),
                    ag.y + u.y * (agent_length * offset),
                    0
                )
        
        # ─────────────────────────────────────────────
        # 6) 色の処理（トランジション対応）
        # ─────────────────────────────────────────────
        send_group_stats(agents, minZ, maxZ)
        
        for ag in agents:
            if in_transition:
                # トランジション中：開始色から目標色へ補間
                if hasattr(ag, 'target_tenge_color'):
                    ag.current_color = vector(
                        ag.tenge_start_color.x + (ag.target_tenge_color.x - ag.tenge_start_color.x) * eased_progress,
                        ag.tenge_start_color.y + (ag.target_tenge_color.y - ag.tenge_start_color.y) * eased_progress,
                        ag.tenge_start_color.z + (ag.target_tenge_color.z - ag.tenge_start_color.z) * eased_progress
                    )
                
                # 色を直接適用
                ag.body.color = ag.current_color
                for ld3, ld2, _ in ag.leds:
                    ld3.color = ld2.color = ag.current_color
            else:
                # 通常時：明度調整済みの色を適用
                # （既に上で設定済みなので、そのまま使用）
                
                # ★色の変化機能を復活（set_leds_tengeを呼び出す）
                # これにより、グループ変更時の色のスムーズな変化が復活
                ag.set_leds_tenge(sim_time, dt)
                
                # 明度調整を適用（set_leds_tengeの後で上書き）
                if ag.group == "B":
                    # Group Bのみ明度調整を適用
                    brightness = getattr(mode_menu, 'groupb_brightness', 1.0)
                    ag.current_color = vector(
                        ag.current_color.x * brightness,
                        ag.current_color.y * brightness,
                        ag.current_color.z * brightness
                    )
                
                # 最終的な色を適用
                ag.body.color = ag.current_color
                for ld3, ld2, _ in ag.leds:
                    ld3.color = ld2.color = ag.current_color

        # 描画 & MQTT 送信
        for ag in agents:
            ag.display()
            send_queue.put(ag)

    elif mode_menu.selected == "魚群モード":
            # ========================================================
            # 魚群モードの初期化とトランジション
            # ========================================================
            detect_radius = detect_radius_fish
            # 群全体の平均高さのゆらぎ (全筒共通、0〜fish_school_drift_range m)
            _n = max(-1.0, min(1.0, pnoise1(sim_time * fish_school_drift_speed + fish_drift_offset, octaves=2) / 0.7))
            fish_school_drift = fish_school_drift_range * (_n + 1.0) / 2.0

            # ── はぐれ個体の状態機械: 離脱 → ポツポツ合流 → 強い波に飲まれて帰還 ──
            if fish_stray_enabled and getattr(mode_menu, 'fish_mode_initialized', False):
                _st = getattr(mode_menu, 'fish_stray_state', 'none')
                if _st == "none":
                    mode_menu.fish_wave_surge = 1.0
                    if sim_time >= mode_menu.fish_stray_next_t:
                        _leader = random.choice(agents)
                        mode_menu.fish_stray_members = {_leader}
                        _center = fish_base_no_person + fish_school_drift
                        mode_menu.fish_stray_dir = 1.0 if _center < (minZ + maxZ) / 2.0 else -1.0
                        mode_menu.fish_stray_end = sim_time + random.uniform(*fish_stray_dur)
                        mode_menu.fish_stray_recruit_t = sim_time + random.uniform(*fish_stray_recruit_s)
                        mode_menu.fish_stray_state = "stray"
                        print(f"[魚群] はぐれ発生: node {_leader.node_id} が群れを離れる "
                              f"({'上' if mode_menu.fish_stray_dir > 0 else '下'}へ {fish_stray_offset_m}m)")
                elif _st == "stray":
                    if sim_time >= mode_menu.fish_stray_recruit_t:
                        mode_menu.fish_stray_recruit_t = sim_time + random.uniform(*fish_stray_recruit_s)
                        _mem = mode_menu.fish_stray_members
                        if len(_mem) < fish_stray_max_n and random.random() < fish_stray_recruit_p:
                            _cands = [a for a in agents if a not in _mem]
                            if _cands:
                                _j = random.choice(_cands)
                                _mem.add(_j)
                                print(f"[魚群] node {_j.node_id} がはぐれ組に合流 (計{len(_mem)}匹)")
                    if sim_time >= mode_menu.fish_stray_end:
                        mode_menu.fish_stray_state = "wave"
                        mode_menu.fish_wave_t0 = sim_time
                        mode_menu.fish_stray_members = set()   # 波に飲まれて全員群れへ
                        print("[魚群] 強い波が来る: はぐれ組は全体の動きに飲み込まれる")
                elif _st == "wave":
                    _wt = sim_time - mode_menu.fish_wave_t0
                    _env = math.sin(math.pi * min(1.0, _wt / fish_wave_surge_s))
                    mode_menu.fish_wave_surge = 1.0 + (fish_wave_surge_amp - 1.0) * _env
                    if _wt >= fish_wave_surge_s:
                        mode_menu.fish_wave_surge = 1.0
                        mode_menu.fish_stray_state = "none"
                        mode_menu.fish_stray_next_t = sim_time + random.uniform(*fish_stray_interval)

            # グローバルなprev_modeの確認（デバッグ用）
            current_prev_mode = getattr(mode_menu, 'global_prev_mode', None)
            
            # モード切り替え検出（より確実な方法）
            if not hasattr(mode_menu, 'fish_mode_initialized') or not mode_menu.fish_mode_initialized:
                print(f"[魚群モード] 初期化開始 (前のモード: {current_prev_mode})")
                mode_menu.fish_mode_initialized = True
                mode_menu.fish_transition_start = sim_time
                mode_menu.fish_transition_duration = 2.0  # 2秒のトランジション
                # はぐれ個体の状態
                mode_menu.fish_stray_state = "none"
                mode_menu.fish_stray_members = set()
                mode_menu.fish_stray_next_t = sim_time + random.uniform(*fish_stray_interval)
                mode_menu.fish_wave_surge = 1.0
                for _ag in agents:
                    _ag.fish_stray_mix = 0.0
                # 群のゆらぎを「高いところ」から始める: ノイズの時間オフセットを、今の sim_time で値が最大付近になるよう選ぶ
                if fish_school_drift_range > 0.0:
                    _best, _best_v = fish_drift_offset, -9.0
                    for _k in range(400):
                        _cand = 37.0 + _k * 0.5
                        _v = pnoise1(sim_time * fish_school_drift_speed + _cand, octaves=2)
                        if _v > _best_v:
                            _best, _best_v = _cand, _v
                    fish_drift_offset = _best
                    _n = max(-1.0, min(1.0, _best_v / 0.7))
                    fish_school_drift = fish_school_drift_range * (_n + 1.0) / 2.0
                    print(f"[魚群モード] 群のゆらぎ開始値 +{fish_school_drift:.2f} m (基準 {fish_base_no_person:.2f} → {fish_base_no_person + fish_school_drift:.2f} m)")
                
                # 各エージェントの開始状態を保存
                for ag in agents:
                    # 現在の状態を確実に保存
                    ag.fish_start_z = ag.z
                    ag.fish_start_yaw = ag.yaw
                    ag.fish_start_pitch = ag.pitch
                    ag.fish_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                    
                    # ダウンライトの状態も保存
                    ag.fish_start_downlight = getattr(ag, 'downlight_brightness', 0.0)
                    
                    # きらめき用の初期化
                    ag.fish_flicker_phase = random.random() * 2 * math.pi  # 位相をランダム化
                    ag.fish_flicker_frequency = 0.1  # 初期は低周波（ゆっくり）
                    
                    # 目標値を設定
                    # ag.fish_target_z = 2.7  # 基準高さ
                    # ag.fish_target_z = 1.0  # 基準高さ
                    ag.fish_target_z = fish_base_no_person + fish_school_drift  # 基準高さ + 群のゆらぎ (通常時の最初の目標と同じにして段差をなくす)

                    ag.fish_target_pitch = 0.0  # 水平
                    ag.fish_target_color = vector(0.0, 0.7, 0.8)  # 青緑系の初期色
                    
                    # 波動の初期値を保存（ジャンプ防止用）
                    initial_wave = pnoise2(ag.i*waveScale + sim_time*0.3,
                                        ag.j*waveScale + sim_time*0.3)
                    ag.fish_initial_wave = initial_wave
                    
                    print(f"  Agent {ag.node_id}: z={ag.fish_start_z:.2f}→{ag.fish_target_z}, "
                        f"pitch={ag.fish_start_pitch:.1f}→{ag.fish_target_pitch}, wave={initial_wave:.3f}")
            
            # 他のモードから切り替わった時のフラグリセット
            if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "魚群モード":
                # 他のモードの初期化フラグをリセット
                mode_menu.shimmer_initialized = False
                mode_menu.tenge_initialized = False
                mode_menu.ceiling_initialized = False
                # 必要に応じて他のモードのフラグも追加
            
            # トランジション進行度を計算
            transition_elapsed = sim_time - getattr(mode_menu, 'fish_transition_start', sim_time)
            transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'fish_transition_duration', 2.0))
            
            # イージング関数（easeInOutCubic）
            if transition_progress < 0.5:
                eased_progress = 4 * transition_progress * transition_progress * transition_progress
            else:
                eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
            
            # トランジション中かどうか
            in_transition = transition_progress < 1.0
            
            # ========================================================
            # 流れベクトルの計算（トランジション中も必要）
            # ========================================================
            flow_vecs = []
            for ag in agents:
                fx = pnoise2(ag.i*noiseScale + noise_time,
                            ag.j*noiseScale + noise_time)
                fy = pnoise2(ag.i*noiseScale + noise_time + 50,
                            ag.j*noiseScale + noise_time + 50)
                v = vector(-fx, -fy, 0).norm()  # 逆向き
                flow_vecs.append(v)

            # ========================================================
            # 各エージェントの更新
            # ========================================================
            for idx, ag in enumerate(agents):
                # Boids計算（トランジション中も行う）
                sep = coh = align = vector(0,0,0)
                cnt = 0
                for jdx in ag.neighbors:
                    if 0 <= jdx < len(agents):
                        nb = agents[jdx]
                        dxy = vector(nb.x - ag.x, nb.y - ag.y, 0)
                        dist = dxy.mag
                        if dist < fish_sep_dist:
                            sep -= dxy / (dist**2 + 1e-3)
                        coh += dxy
                        align += flow_vecs[jdx]
                        cnt += 1

                if cnt:
                    coh /= cnt
                    align /= cnt

                steer = (sep*1.8 +
                        coh * fish_coh_factor +
                        align * fish_align_factor +
                        flow_vecs[idx])

                # 目標方向
                steer = steer.norm()
                tgt_yaw = math.degrees(math.atan2(steer.y, steer.x))
                tgt_pitch = 0  # 水平泳ぎ

                # 尾びれオシレータ
                phase = ag.idx * 0.7
                osc = fin_osc_amp_deg * math.sin(2*math.pi*fin_osc_freq_hz*sim_time + phase)
                
                # トランジション中は振幅を抑える
                if in_transition:
                    osc *= eased_progress
                
                tgt_yaw += osc

                # ========================================================
                # 位置・姿勢の更新（トランジション処理込み）
                # ========================================================
                
                if in_transition:
                    # Z座標のトランジション（確実に開始値から目標値へ）
                    ag.z = ag.fish_start_z + (ag.fish_target_z - ag.fish_start_z) * eased_progress
                    
                    # Pitchのトランジション（確実に開始値から目標値へ）
                    ag.pitch = ag.fish_start_pitch + (ag.fish_target_pitch - ag.fish_start_pitch) * eased_progress
                    
                    # Yawのトランジション（目標方向に向かって徐々に調整）
                    dyaw = ((tgt_yaw - ag.yaw + 540) % 360) - 180
                    # トランジション中は回転速度を調整
                    k = min(1.0, ease_speed * dt * eased_progress)
                    ag.yaw += dyaw * k
                    
                    # 色のトランジション（確実に開始色から目標色へ）
                    base_color = vector(
                        ag.fish_start_color.x + (ag.fish_target_color.x - ag.fish_start_color.x) * eased_progress,
                        ag.fish_start_color.y + (ag.fish_target_color.y - ag.fish_start_color.y) * eased_progress,
                        ag.fish_start_color.z + (ag.fish_target_color.z - ag.fish_start_color.z) * eased_progress
                    )
                else:
                    # 通常のイージング
                    k = min(1.0, ease_speed * dt)
                    dyaw = ((tgt_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * k
                    ag.pitch += (tgt_pitch - ag.pitch) * k
                    
                    # 基本色
                    base_color = ag.fish_target_color

                # ========================================================
                # Z座標の波動（人を避ける動作）
                # ========================================================

                z_wave = pnoise2(ag.i*waveScale + sim_time*0.3,
                                ag.j*waveScale + sim_time*0.3)

                # 人との距離に基づいて振幅と中心高さを計算
                min_amplitude = 0.3
                max_amplitude = 0.4
                avoid_radius = 3.0  # 逃げ始める半径
                # avoid_radius = 0.0  # 逃げ始める半径


                # base_height_with_person = 1.0
                base_height_with_person = vz(2.5)
                # NMW は人検出なし: 手の届かない高さにキープ (基準 2.5 → 帯 2.1〜3.9m)。コモネは従来どおり 2.0
                base_height_without_person = fish_base_no_person

                # 各観客からの影響を計算
                amplitude_factor = 1.0
                height_factor = 1.0

                # ★自律モード判定用の変数
                closest_person = None
                closest_dist = float('inf')

                for person in audiences:
                    dist = math.hypot(person.x - ag.x, person.y - ag.y)
                    
                    # 最も近い人を記録
                    if dist < closest_dist:
                        closest_dist = dist
                        closest_person = person
                    
                    # 既存の逃げ動作の計算（2.5m以内）
                    if dist < avoid_radius:
                        t = dist / avoid_radius
                        # 急峻なイージング: 近づいた瞬間にガッと反応
                        smooth_t = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
                        person_factor = smooth_t
                        amplitude_factor = min(amplitude_factor, person_factor)
                        height_factor = min(height_factor, person_factor)

                # 魚群モードでは自律モードを使わない
                ag.autonomous_mode = False
                ag.update_autonomous_indicator()

                # 最終的な振幅を計算（既存のロジックそのまま）
                wave_amplitude = min_amplitude + (max_amplitude - min_amplitude) * amplitude_factor
                wave_amplitude *= getattr(mode_menu, 'fish_wave_surge', 1.0)   # 飲み込む波

                # 基準高さを計算（既存のロジックそのまま）
                current_base_height = base_height_without_person + (base_height_with_person - base_height_without_person) * (1.0 - height_factor)
                current_base_height += fish_school_drift   # 群全体のゆらぎ (上方向に 0〜+1m)

                # 目標のZ座標（波動を含む最終位置）
                target_z_with_wave = current_base_height + z_wave * wave_amplitude

                # 波動効果の段階的適用（トランジション後も3秒かけて）
                wave_ramp_duration = 3.0
                time_since_transition = sim_time - getattr(mode_menu, 'fish_transition_start', sim_time) - getattr(mode_menu, 'fish_transition_duration', 2.0)

                if in_transition:
                    # トランジション中：開始位置から基準高さへ
                    ag.z = ag.fish_start_z + (ag.fish_target_z - ag.fish_start_z) * eased_progress
                elif time_since_transition < wave_ramp_duration:
                    # トランジション直後：基準高さから波動込みの高さへ徐々に移行
                    wave_progress = time_since_transition / wave_ramp_duration
                    # easeInOutでスムーズに
                    if wave_progress < 0.5:
                        wave_eased = 2.0 * wave_progress * wave_progress
                    else:
                        wave_eased = 1.0 - pow(-2.0 * wave_progress + 2.0, 2) / 2.0
                    
                    # 初期波動値から現在の波動値へ補間（ジャンプ防止）
                    initial_wave = getattr(ag, 'fish_initial_wave', 0.0)
                    interpolated_wave = initial_wave + (z_wave - initial_wave) * wave_eased
                    
                    # 波動効果も徐々に適用 (基準はゆらぎ込みの現在値: ランプ終了時に段差が出ないように)
                    ag.z = current_base_height + interpolated_wave * wave_amplitude * wave_eased
                else:
                    # 通常時：完全な波動効果 + はぐれ組のブレンド
                    _mix_tgt = 1.0 if ag in getattr(mode_menu, 'fish_stray_members', ()) else 0.0
                    _m = getattr(ag, 'fish_stray_mix', 0.0)
                    _m += (_mix_tgt - _m) * min(1.0, dt / fish_stray_mix_tau)
                    ag.fish_stray_mix = _m
                    if _m > 0.001:
                        # はぐれは群れの波に同期しない: 自分だけのゆっくりした漂い
                        _stray_z = (current_base_height
                                    + mode_menu.fish_stray_dir * fish_stray_offset_m
                                    + 0.22 * pnoise1(sim_time * 0.22 + ag.node_id * 7.31))
                        ag.z = target_z_with_wave * (1.0 - _m) + _stray_z * _m
                    else:
                        ag.z = target_z_with_wave

                # 高さの制限
                ag.z = max(minZ, min(maxZ, ag.z))

                # ジオメトリ更新
                update_geometry(ag)
                # z_wave = pnoise2(ag.i*waveScale + sim_time*0.3,
                #                 ag.j*waveScale + sim_time*0.3)
                
                # # 人との距離に基づいて振幅と中心高さを計算
                # min_amplitude = 0.2
                # max_amplitude = 0.3
                # # avoid_radius = 1.5
                # avoid_radius = detect_radius

                # base_height_with_person = 2.0
                # # base_height_without_person = 2.0
                
                # # 各観客からの影響を計算
                # amplitude_factor = 1.0
                # height_factor = 1.0
                
                # for person in audiences:
                #     dist = math.hypot(person.x - ag.x, person.y - ag.y)
                    
                #     if dist < avoid_radius:
                #         t = dist / avoid_radius
                #         smooth_t = t * t * (3 - 2 * t)
                #         person_factor = smooth_t
                #         amplitude_factor = min(amplitude_factor, person_factor)
                #         height_factor = min(height_factor, person_factor)
                
                # # 最終的な振幅を計算
                # wave_amplitude = min_amplitude + (max_amplitude - min_amplitude) * amplitude_factor
                
                # # 基準高さを計算
                # current_base_height = base_height_without_person + (base_height_with_person - base_height_without_person) * (1 - height_factor)
                
                # # 目標のZ座標（波動を含む最終位置）
                # target_z_with_wave = current_base_height + z_wave * wave_amplitude
                
                # # 波動効果の段階的適用（トランジション後も3秒かけて）
                # wave_ramp_duration = 3.0
                # time_since_transition = sim_time - getattr(mode_menu, 'fish_transition_start', sim_time) - getattr(mode_menu, 'fish_transition_duration', 2.0)
                
                # if in_transition:
                #     # トランジション中：開始位置から基準高さへ
                #     ag.z = ag.fish_start_z + (ag.fish_target_z - ag.fish_start_z) * eased_progress
                # elif time_since_transition < wave_ramp_duration:
                #     # トランジション直後：基準高さから波動込みの高さへ徐々に移行
                #     wave_progress = time_since_transition / wave_ramp_duration
                #     # easeInOutでスムーズに
                #     if wave_progress < 0.5:
                #         wave_eased = 2 * wave_progress * wave_progress
                #     else:
                #         wave_eased = 1 - pow(-2 * wave_progress + 2, 2) / 2
                    
                #     # 初期波動値から現在の波動値へ補間（ジャンプ防止）
                #     initial_wave = getattr(ag, 'fish_initial_wave', 0.0)
                #     interpolated_wave = initial_wave + (z_wave - initial_wave) * wave_eased
                    
                #     # 波動効果も徐々に適用
                #     ag.z = ag.fish_target_z + interpolated_wave * wave_amplitude * wave_eased
                # else:
                #     # 通常時：完全な波動効果
                #     ag.z = target_z_with_wave
                
                # # 高さの制限
                # ag.z = max(minZ, min(maxZ, ag.z))

                # # ジオメトリ更新
                # update_geometry(ag)

                # ========================================================
                # LED色のきらめき（徐々に周波数を上げる）
                # ========================================================
                
                # きらめきの周波数を徐々に上げる
                if in_transition:
                    # 0.1Hz（ゆっくり）から10Hz（速い）へ
                    target_frequency = 10.0
                    ag.fish_flicker_frequency = 0.1 + (target_frequency - 0.1) * eased_progress
                    
                    # 色相の変化幅も徐々に増やす
                    hue_variation = 0.02 + 0.13 * eased_progress  # 0.02→0.15
                    brightness_variation = 0.05 + 0.25 * eased_progress  # 0.05→0.3
                else:
                    ag.fish_flicker_frequency = 10.0
                    hue_variation = 0.15
                    brightness_variation = 0.3
                
                # きらめきの計算（各エージェントの位相を使用）
                
                # X座標に基づくバイアスを計算
                x_min = -6.0  # 実際の最小X座標に合わせて調整
                x_max = 6.0   # 実際の最大X座標に合わせて調整
                x_normalized = (ag.x - x_min) / (x_max - x_min)  # 0から1に正規化
                
                # 位置によるバイアス（-1から1の範囲）
                # 左端で-1（緑寄り）、右端で+1（青寄り）
                position_bias = (x_normalized - 0.5) * 2.0
                
                # steer.xと位置バイアスを組み合わせる
                # 端に行くほど位置バイアスの影響を強くする
                edge_strength = abs(position_bias)  # 0から1
                
                # 中央では steer.x の影響が強く、端では position_bias の影響が強い
                combined_value = steer.x * (1.0 - edge_strength * 0.7) + position_bias * edge_strength * 0.8
                
                # -1から1の範囲にクリップ
                combined_value = max(-1.0, min(1.0, combined_value))
                
                # 色相の計算（元の計算式を維持）
                hue = (0.55 + combined_value * hue_variation) % 1.0
                
                # きらめきの明度計算
                flick = 0.7 + brightness_variation * math.sin(ag.fish_flicker_frequency * sim_time + ag.fish_flicker_phase)
                
                # 明度を制限（暗くなりすぎない）
                flick = max(0.5, min(1.0, flick))
                
                r, g, b = colorsys.hsv_to_rgb(hue, 0.8, flick)
                flicker_color = vector(r, g, b)
                
                # トランジション中は基本色ときらめき色をブレンド
                if in_transition:
                    # きらめきの影響を徐々に強くする
                    blend_factor = eased_progress * 0.7  # 最大70%までブレンド
                    final_color = base_color * (1 - blend_factor) + flicker_color * blend_factor
                else:
                    final_color = flicker_color
                
                ag.current_color = final_color
                
                # ========================================================
                # ダウンライトのランダムきらめき
                # ========================================================
                if not hasattr(ag, 'downlight_flicker_time'):
                    ag.downlight_flicker_time = -999.0
                    ag.downlight_base = 0.0
                
                flicker_duration = 0.5
                
                # トランジション中はきらめきを抑制
                trigger_probability = 0.017 if not in_transition else 0.017 * eased_progress
                
                if random.random() < trigger_probability:
                    ag.downlight_flicker_time = sim_time
                
                flicker_age = sim_time - ag.downlight_flicker_time
                if 0 <= flicker_age <= flicker_duration:
                    t = flicker_age / flicker_duration
                    intensity = math.sin(t * math.pi)
                    # max_intensity = 0.3 if not in_transition else 0.3 * eased_progress
                    max_intensity = 0.03 if not in_transition else 0.03 * eased_progress
                    ag.downlight_brightness = intensity * max_intensity
                else:
                    # トランジション中は徐々に消灯
                    if in_transition:
                        ag.downlight_brightness = ag.fish_start_downlight * (1 - eased_progress)
                    else:
                        ag.downlight_brightness = 0.0
                
                # ダウンライト表示更新
                # if time_since_transition < (wave_ramp_duration + 3.0):
                update_downlight_display(ag)
            
            # ========================================================
            # 描画・LED・MQTT出力
            # ========================================================
            for ag in agents:
                ag.display()
                ag.body.color = ag.current_color
                for ld3, ld2, _ in ag.leds:
                    ld3.color = ld2.color = ag.current_color
                send_queue.put(ag)

    # ------------------------------------------------------------
    elif mode_menu.selected == "蜂シマーモード":
    # ------------------------------------------------------------
        detect_radius = detect_radius_shimmer
        # --- 1) 各種パラメータ（先に定義） ---
        shim_base_freq_hz = 1.0
        shim_base_amp_m   = 0.005
        shim_wave_speed   = 1.2
        shim_trigger_mean = 3.0
        shim_front_tol    = 0.35

        yaw_peak_deg  = 90.0
        yaw_rise_s    = 0.5
        yaw_decay_tau = 0.8

        # drop_m_norm   = -0.15
        drop_m_norm   = 0.15
        # drop_down_s_n = 0.2
        drop_down_s_n = 0.61   # 0.15m ÷ 0.61秒 ≈ 0.245m/s
        drop_up_s_n   = 1.5
        drop_total_n  = drop_down_s_n + drop_up_s_n

        # rare_prob     = 0.03 # was 0.002
        # rare_factor   = 4 # was 6 
        drop_m_rare   = drop_m_norm * rare_factor
        drop_down_s_r = drop_down_s_n * rare_factor
        drop_up_s_r   = drop_up_s_n   * rare_factor
        drop_total_r  = drop_down_s_r + drop_up_s_r
        
        # 逃げ判定を行う時間窓（レアドロップ開始から何秒まで？）
        escape_window_s = 10.0      # ← レアドロップ全期間をカバーするように延長
        escape_radius = 2.0         # 逃げる判定半径
        
        color_rise_s   = 0.5
        flash_rise_s   = 0.2
        flash_decay_s  = 1.5
        white_mix_peak = 0.5
        bright_peak    = 0.5
        
        # ★新しい光量パラメータ
        brightness_rise_s = 0.35    # 明るくなるまでの時間
        brightness_hold_s = 0.15    # 最大明度を保持する時間
        brightness_decay_s = 2.0    # 暗くなるまでの時間
        brightness_min = 0.4        # 最小明度（30%）
        
        # ★改善：モード開始時の初期化チェック
        if not hasattr(mode_menu, 'shimmer_initialized') or not mode_menu.shimmer_initialized:
            print(f"[シマーモード] 初期化開始")
            mode_menu.shimmer_initialized = True
            mode_menu.shimmer_transition_start = sim_time
            mode_menu.shimmer_transition_duration = 2.0  # 2秒のトランジション（他モードと統一）
            
            # 各エージェントの現在位置を記憶
            for ag in agents:
                ag.shimmer_start_z = ag.z
                ag.shimmer_start_yaw = ag.yaw
                ag.shimmer_start_pitch = ag.pitch
                ag.shimmer_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                
                # デフォルトの正位置を設定
                # ag.shimmer_default_z = 1.0  # シマーモードの基準高さ
                ag.shimmer_default_z = vz(2.5)  # シマーモードの基準高さ
                ag.shimmer_default_pitch = 0.0
                ag.shimmer_default_color = vector(0.1, 0.1, 0.1)  # 黄色系
                
                # シマーモード用の初期化
                ag.yaw0 = ag.yaw
                ag.z0 = ag.shimmer_default_z  # 正位置をベースに
                ag.face_dir = ag.yaw0
                ag.actual_face_dir = ag.yaw0
                ag.last_had_audience = False  # 観客検出状態を初期化
                ag.kick_time = ag.drop_time = ag.color_t0 = -999.0
                ag.kick_peak = 0.0
                ag.drop_mode = "norm"
                ag.current_color = ag.shimmer_default_color
                ag.color_from = ag.color_to = ag.current_color
                ag.drop_down_s = drop_down_s_n
                ag.drop_up_s = drop_up_s_n
                ag.drop_total = drop_total_n
                ag.drop_m = drop_m_norm
                
                # ★光量管理用の初期化
                ag.brightness_start_time = -999.0
                ag.target_brightness = brightness_min
                ag.current_brightness = brightness_min
                
                print(f"  Agent {ag.node_id}: z={ag.shimmer_start_z:.2f}→{ag.shimmer_default_z}, "
                      f"yaw={ag.shimmer_start_yaw:.1f}, pitch={ag.shimmer_start_pitch:.1f}")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "蜂シマーモード":
            mode_menu.fish_mode_initialized = False
            mode_menu.tenge_mode_initialized = False
            mode_menu.ceiling_mode_initialized = False
            # 波イベントもクリア
            wave_events.clear()
        
        # ★トランジション進行度を計算
        transition_elapsed = sim_time - getattr(mode_menu, 'shimmer_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'shimmer_transition_duration', 2.0))
        
        # イージング関数（easeInOutCubic）
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress * transition_progress * transition_progress
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        
        # トランジション中かどうか
        in_transition = transition_progress < 1.0
        
        # ★トランジション中は波を発生させない
        if in_transition:
            next_shim_time = sim_time + mode_menu.shimmer_transition_duration - transition_elapsed + 0.5
        
        # --- 2) 波発生処理（トランジション完了後のみ） ---
        if not in_transition and sim_time >= next_shim_time:

            # ★前回の波の色相を初期化（最初の1回目）
            if not hasattr(mode_menu, 'last_wave_hue'):
                mode_menu.last_wave_hue = random.random()
            # 波の色・震源ノード・進行方向を決定
            # hue = random.random()
            # ★前回の色相から±0.2以内で変化
            hue_change = random.uniform(-0.225, 0.225)
            hue = mode_menu.last_wave_hue + hue_change
            
            # 0-1の範囲に収める（ラップアラウンド）
            hue = hue % 1.0
            if hue < 0:
                hue += 1.0
            
            # 新しい色相を保存
            mode_menu.last_wave_hue = hue
            r, g, b = colorsys.hsv_to_rgb(hue, 0.4, 1) # 彩度 0.5, 明度 1.0
            wave_col = vector(r, g, b)

            ori = random.choice(agents)
            wdir = math.degrees(math.atan2(centerY - ori.y, centerX - ori.x))

            # 各ノードについて"トリガー時刻"を計算してリストに入れる
            events = []
            for ag in agents:
                # 震源→エージェント間の距離
                dist = math.hypot(ag.x - ori.x, ag.y - ori.y)

                # 正確な到達時刻
                t_trigger = sim_time + dist / shim_wave_speed

                # 同一距離上のノードが完全同時に鳴らないように小さな乱数を足す（既存）
                jitter = random.uniform(0.0, 0.05)
                t_trigger += jitter
                
                # 新規：順序が入れ替わるほどの大きなランダム遅延
                if dist < 2.0:  # 震源近く（2m以内）
                    random_delay = random.uniform(0, 0.5)
                elif dist < 5.0:  # 中距離（2-5m）
                    random_delay = random.uniform(0, 1.0)
                else:  # 遠距離（5m以上）
                    random_delay = random.uniform(0, 1.5)
                
                t_trigger += random_delay

                # 各イベントには「t_trigger / 該当エージェント / wave_color / wave_dir」をまとめておく
                events.append((t_trigger, ag, wave_col, wdir))

            # 時刻順にソートしてから wave_events にプッシュ
            events.sort(key=lambda x: x[0])
            wave_events.append({
                'origin': (ori.x, ori.y),
                'origin_id': ori.node_id,  # 震源ノードのIDを追加
                't0': sim_time,
                'events': events
            })

            # 次の波を発生させるタイミングを決定
            next_shim_time = sim_time + random.expovariate(1/shim_trigger_mean)

        # --- 3) 各ノードの共通更新処理 ---
        for ag in agents:
            # ★トランジション中の処理
            if in_transition:
                # 位置の補間
                ag.z = ag.shimmer_start_z + (ag.shimmer_default_z - ag.shimmer_start_z) * eased_progress
                ag.pitch = ag.shimmer_start_pitch + (ag.shimmer_default_pitch - ag.shimmer_start_pitch) * eased_progress
                # yawは維持または少しずつ調整
                
                # 色の補間
                ag.current_color = vector(
                    ag.shimmer_start_color.x + (ag.shimmer_default_color.x - ag.shimmer_start_color.x) * eased_progress,
                    ag.shimmer_start_color.y + (ag.shimmer_default_color.y - ag.shimmer_start_color.y) * eased_progress,
                    ag.shimmer_start_color.z + (ag.shimmer_default_color.z - ag.shimmer_start_color.z) * eased_progress
                )
                
                # z0を現在位置に設定（トランジション完了時にスムーズに繋がるように）
                ag.z0 = ag.z
                
                # ベースの振動を徐々に開始
                z_off = math.sin(2*math.pi*shim_base_freq_hz*sim_time + ag.idx*0.7) * shim_base_amp_m * eased_progress
                ag.z = clamp(ag.z + z_off, minZ, maxZ)
                
                # ジオメトリ更新
                update_geometry(ag)
                
                # 色を適用（筒も含む）
                ag.body.color = ag.current_color
                for ld3, ld2, _ in ag.leds:
                    ld3.color = ld2.color = ag.current_color
                    
                # 自律モード表示を更新（トランジション中はオフ）
                ag.autonomous_mode = False
                ag.update_autonomous_indicator()
                
                continue  # トランジション中は通常処理をスキップ
            
            # ★以下、通常のシマーモード処理
            # z_off のベース（サイン波で上下振動）
            z_off = math.sin(2*math.pi*shim_base_freq_hz*sim_time + ag.idx*0.7) * shim_base_amp_m

            # (1) 初期化（既に初期化済みなのでスキップ可能）
            if not hasattr(ag, "yaw0"):
                ag.yaw0       = ag.yaw
                ag.z0         = ag.z
                ag.face_dir   = ag.yaw0
                ag.actual_face_dir = ag.yaw0
                ag.kick_time  = ag.drop_time = ag.color_t0 = -999.0
                ag.kick_peak  = 0.0
                ag.drop_mode  = "norm"
                ag.current_color = vector(0.5, 0.5, 0.0)
                ag.color_from = ag.color_to = ag.current_color

                # ここで通常ドロップのパラメータをセットしておく
                ag.drop_mode   = "norm"
                ag.drop_down_s = drop_down_s_n
                ag.drop_up_s   = drop_up_s_n
                ag.drop_total  = drop_total_n
                ag.drop_m      = drop_m_norm
                
                # ★光量管理用の初期化
                ag.brightness_start_time = -999.0
                ag.target_brightness = brightness_min
                ag.current_brightness = brightness_min

            # (2) レアドロップ中は「波の判定」を受けないフラグを立てる
            if ag.drop_mode == "rare" and sim_time - ag.drop_time < drop_total_r:
                wave_hit_allowed = False
            else:
                wave_hit_allowed = True
                ag.drop_mode = "norm"  # レア期間を過ぎたら通常に戻す

            # ★(3) 観客検出と自律モード判定
            closest = None
            min_dist = float('inf')
            
            # レアドロップ中は距離制限なしで最も近い観客を探す
            if ag.drop_mode == "rare":
                for p in audiences:
                    d = math.hypot(p.x - ag.x, p.y - ag.y)
                    if d < min_dist:
                        min_dist = d
                        closest = p
            else:
                # 通常時は検出半径内の観客を探す
                for p in audiences:
                    d = math.hypot(p.x - ag.x, p.y - ag.y)
                    if d < detect_radius and d < min_dist:
                        min_dist = d
                        closest = p
            
            # 目標方向の計算
            if closest:
                dx, dy = closest.x - ag.x, closest.y - ag.y
                dz = closest.height - ag.z
                target_yaw = math.degrees(math.atan2(dy, dx))
                target_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
                target_pitch = max(-60, min(60, target_pitch))
                
                ag.autonomous_mode = False
            else:
                ag.autonomous_mode = False
                target_yaw = ag.actual_face_dir
                target_pitch = 0

            # ★(4) 回転処理（修正版）
            k_age = sim_time - ag.kick_time
            
            # 波のキックによる回転
            yaw_kick = (0 if k_age < 0 else
                        yaw_peak_deg * k_age / yaw_rise_s if k_age <= yaw_rise_s else
                        yaw_peak_deg * math.exp(-(k_age - yaw_rise_s) / yaw_decay_tau))
            
            # 観客がいる場合はイージングで向きを変える
            if closest:
                # 観客への方向にイージング
                dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                ease_factor = 0.1
                if ag.drop_mode == "rare":
                    ease_factor = 0.15  # レアドロップ時は少し速く反応
                ag.yaw += dyaw * ease_factor
                ag.actual_face_dir = ag.yaw  # ★実際の向きを更新
                
                # Pitchもイージング
                dpitch = target_pitch - ag.pitch
                ag.pitch += dpitch * ease_factor
            else:
                # ★観客がいない場合の処理を改善
                # actual_face_dirに向かってイージングで戻る
                if hasattr(ag, 'last_had_audience') and ag.last_had_audience:
                    # 観客がいなくなった直後：現在のyawをactual_face_dirとして保存
                    ag.actual_face_dir = ag.yaw
                    ag.last_had_audience = False
                
                # 波のキックを適用した目標方向
                desired_yaw = ag.actual_face_dir + yaw_kick
                dyaw = ((desired_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * 0.1  # イージングで滑らかに
                
                # actual_face_dirは波の影響を受けて徐々に更新
                if abs(yaw_kick) > 1:  # 波のキックが有効な時のみ更新
                    ag.actual_face_dir += yaw_kick * 0.02  # ゆっくり更新
                    
                # Pitchは0に向かってイージング
                ag.pitch += (0 - ag.pitch) * 0.1
            
            # 観客検出状態を記録
            ag.last_had_audience = (closest is not None)
            
            # actual_pitchを更新
            ag.actual_pitch = ag.pitch

            # ★(5) 自律モードのビジュアル更新
            ag.update_autonomous_indicator()

            # ── ドロップ処理（改良版：鬼さんこちら） ─────────────────────────────────────────────────
            d_age = sim_time - ag.drop_time
            
            # ★ レアドロップ時の特別な処理
            if ag.drop_mode == "rare":
                # 最新の距離を計算
                current_dist = float('inf')
                if closest:  # closestは上で計算済み
                    current_dist = min_dist
                
                # 逃げ判定と速度調整
                escape_active = False
                if current_dist < escape_radius and d_age < drop_total_r:
                    escape_active = True
                    # 下降中に人が近づいた → 即座に上昇フェーズへ
                    if d_age < ag.drop_down_s:
                        ag.drop_time = sim_time - ag.drop_down_s
                        d_age = ag.drop_down_s
                        print(f"鬼さん逃げる! ID {ag.node_id}, 距離: {current_dist:.1f}m")
                
                # ドロップ計算
                if d_age < 0:
                    drop_off = 0
                elif d_age <= ag.drop_down_s:
                    # 下降フェーズ
                    drop_off = -ag.drop_m * (d_age / ag.drop_down_s)
                elif d_age <= ag.drop_total:
                    # 上昇フェーズ
                    progress = (d_age - ag.drop_down_s) / ag.drop_up_s
                    
                    # 逃げモード時は速度を上げる
                    if escape_active:
                        # 2〜3倍速で上昇
                        speed_factor = 2.0 + (escape_radius - current_dist) / escape_radius
                        progress = min(1.0, progress * speed_factor)
                    
                    drop_off = -ag.drop_m * (1 - progress)
                else:
                    drop_off = 0
                    # レアドロップ終了
                    ag.drop_mode = "norm"
                    ag.autonomous_mode = False
            else:
                # 通常のドロップ処理
                if d_age < 0:
                    drop_off = 0
                elif d_age <= ag.drop_down_s:
                    drop_off = -ag.drop_m * (d_age / ag.drop_down_s)
                elif d_age <= ag.drop_total:
                    drop_off = -ag.drop_m * (1 - (d_age - ag.drop_down_s) / ag.drop_up_s)
                else:
                    drop_off = 0

            # ── 色のベース計算 ─────────────────────────────────────────────
            if sim_time - ag.color_t0 < color_rise_s:
                t = (sim_time - ag.color_t0) / color_rise_s
                base_col = ag.color_from * (1 - t) + ag.color_to * t
            else:
                base_col = ag.color_to

            # ★新しい光量システム
            time_since_brightness_start = sim_time - ag.brightness_start_time
            
            if time_since_brightness_start < 0:
                # まだ開始していない
                ag.current_brightness = brightness_min
            elif time_since_brightness_start < brightness_rise_s:
                # 明るくなるフェーズ（イージング）
                t = time_since_brightness_start / brightness_rise_s
                # easeOutCubic
                t = 1 - pow(1 - t, 3)
                ag.current_brightness = brightness_min + (1.0 - brightness_min) * t
            elif time_since_brightness_start < brightness_rise_s + brightness_hold_s:
                # 最大明度を保持
                ag.current_brightness = 1.0
            elif time_since_brightness_start < brightness_rise_s + brightness_hold_s + brightness_decay_s:
                # 暗くなるフェーズ
                t = (time_since_brightness_start - brightness_rise_s - brightness_hold_s) / brightness_decay_s
                # 線形減衰
                ag.current_brightness = 1.0 - (1.0 - brightness_min) * t
            else:
                # 完全に暗くなった
                ag.current_brightness = brightness_min
                # ★★★ ここに追加 ★★★
                # 待機時の明滅（Z軸の動きと連動）
                brightness_wave = math.sin(2*math.pi*shim_base_freq_hz*sim_time + ag.idx*0.7)
                # ±0.05の範囲で変動
                ag.current_brightness = brightness_min + brightness_wave * 0.05
                # 範囲を制限（0.0〜1.0）
                ag.current_brightness = max(0.0, min(1.0, ag.current_brightness))
            # 色に明度を適用
            col = base_col * ag.current_brightness
            col = vector(min(1, col.x), min(1, col.y), min(1, col.z))
            # ★ここに彩度調整を追加
            col = reduce_saturation(col, 0.75)  # 彩度を半分に
            ag.current_color = col

            # ── 近接観客強調 (通常ドロップのみ) ─────────────────────────────────
            if ag.drop_mode == "norm":
                for p in audiences:
                    if math.hypot(p.x - ag.x, p.y - ag.y) < 1:
                        z_off *= 2
                        break

            # ── 各エージェントの最終的な z 座標 / 表示更新 ──────────────
            final_z = ag.z0 + z_off + drop_off
            
            # ★安全性チェック：急激な変化を防ぐ
            max_z_change = 0.5  # 1フレームでの最大変化量
            if hasattr(ag, 'prev_z'):
                z_change = final_z - ag.prev_z
                if abs(z_change) > max_z_change:
                    # 変化量を制限
                    final_z = ag.prev_z + max_z_change * (1 if z_change > 0 else -1)
                    print(f"[安全性] Agent {ag.node_id}: z変化を制限 {z_change:.2f} -> {final_z - ag.prev_z:.2f}")
            
            ag.z = clamp(final_z, minZ, maxZ)
            ag.prev_z = ag.z  # 次フレーム用に保存
            
            update_geometry(ag)
            
            # ★筒の色も更新
            ag.body.color = ag.current_color
            for l3, l2, _ in ag.leds:
                l3.color = l2.color = ag.current_color

        # --- 4) wave_events をチェックして、『sim_time >= t_trigger』のイベントだけを順次発火する ---
        new_wave_events = []
        for wave in wave_events:
            remaining = []
            for (t_trigger, ag, wcol, wdir) in wave['events']:
                if sim_time >= t_trigger:
                    # ★ レアドロップ中かチェック
                    if ag.drop_mode == "rare" and sim_time - ag.drop_time < drop_total_r:
                        # レアドロップ中は波を無視
                        remaining.append((t_trigger, ag, wcol, wdir))
                        continue
                    
                    # (a) ── 波にぶつかった瞬間の処理 ───────────────────────────
                    
                    # レアドロップの判定を追加
                    if random.random() < rare_prob:  # 0.02 = 2%の確率
                        ag.drop_mode = "rare"
                        ag.escape_triggered = False  # リセット
                        ag.drop_m = drop_m_rare       # 通常の6倍の深さ
                        ag.drop_down_s = drop_down_s_r # 通常の6倍の時間
                        ag.drop_up_s = drop_up_s_r     # 通常の6倍の時間
                        ag.drop_total = drop_total_r   # 合計時間も6倍
                        rel = 8.0  # 音も長く
                    else:
                        ag.drop_mode = "norm"
                        ag.drop_m = drop_m_norm
                        ag.drop_down_s = drop_down_s_n
                        ag.drop_up_s = drop_up_s_n
                        ag.drop_total = drop_total_n
                        rel = random.uniform(1.0, 2.0)
                    
                    atk = random.uniform(0.001, 0.009)
                    fAtk = random.uniform(0.001, 0.02)
                    vibRate = random.uniform(0.1, 10)
                    vibDepth = random.uniform(0.01, 0.5)
                    amp = random.uniform(0.03, 0.08)

                    # 震源からの距離を計算
                    distance = math.hypot(ag.x - wave['origin'][0], ag.y - wave['origin'][1])
                    
                    # 震源ノードのIDを送信
                    osc_client_max.send_message(
                        "/shim",
                        [int(wave['origin_id']), atk, rel, fAtk, vibRate, vibDepth, amp, distance]
                    )

                    # z_off を強制的に大きくして跳ね上げ
                    ag.z = clamp(ag.z + shim_base_amp_m * 4, minZ, maxZ)
                    
                    # ★重要：基準高さは維持（元の高さに戻るように）
                    # ag.z0 = ag.z  # これを削除！z0は更新しない

                    # ノードのステートを初期化／更新
                    ag.kick_time = sim_time
                    ag.kick_peak = yaw_peak_deg
                    ag.drop_time = sim_time
                    ag.face_dir = wdir  # ★注意：face_dirは波の方向を保持（参考値）
                    # actual_face_dirは観客がいる時は更新しない
                    if not closest:
                        ag.actual_face_dir = wdir
                    ag.color_from = ag.current_color
                    ag.color_to = wcol
                    ag.color_t0 = sim_time
                    
                    # ★光量システムの開始
                    ag.brightness_start_time = sim_time

                    # ────────────────────────────────────────────────────────────
                else:
                    remaining.append((t_trigger, ag, wcol, wdir))

            # まだ消費していないイベントが残っていれば続行
            if remaining:
                wave['events'] = remaining
                new_wave_events.append(wave)

        wave_events = new_wave_events

        # ─── 8) 描画・LED・MQTT 出力 ───────────────────────
        for ag in agents:
            ag.display()
            # ag.set_leds()
            # ─ OSC 出力 ─────────────────────────────────────────
            if 0 <= sim_time - ag.drop_time <= ag.drop_total:
                # ★ 明るさは RGB の最大値をそのまま 0.0-1.0 で
                brightness = max(ag.current_color.x,
                                ag.current_color.y,
                                ag.current_color.z)
            send_queue.put(ag)
    

    # ─── 舞台挨拶モード ────────────────────────────────
    elif mode_menu.selected == "舞台挨拶モード":
        # ========================================================
        # 舞台挨拶モードの初期化
        # ========================================================
        if not hasattr(mode_menu, 'greeting_initialized') or not mode_menu.greeting_initialized:
            print(f"[舞台挨拶モード] 初期化開始")
            mode_menu.greeting_initialized = True
            mode_menu.greeting_start_time = sim_time
            
            # シーケンス管理用の変数
            mode_menu.greeting_phase = "move_up"  # 現在のフェーズ
            mode_menu.phase_start_time = sim_time
            mode_menu.spotlight_29_brightness = 0.0
            mode_menu.others_spotlight_triggered = False
            mode_menu.spotlight_index = 1  # ID1から開始
            mode_menu.last_spotlight_time = 0
            
            # 各エージェントの初期状態を保存
            for ag in agents:
                ag.greeting_start_z = ag.z
                ag.greeting_start_yaw = ag.yaw
                ag.greeting_start_pitch = ag.pitch
                ag.greeting_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                ag.greeting_led_brightness = 0.0
                ag.greeting_hue = 0.0
                ag.greeting_rotation_start = 0
                
                # 初期化
                ag.autonomous_mode = False
                ag.pitch = 0
                ag.actual_pitch = 0
                ag.downlight_brightness = 0.0  # ダウンライト初期化
                
                print(f"  Agent {ag.node_id}: z={ag.greeting_start_z:.2f}→2.7m")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "舞台挨拶モード":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.ceiling_mode_initialized = False
            mode_menu.tenge_initialized = False
        
        # 現在時刻と経過時間
        current_time = sim_time
        phase_elapsed = current_time - mode_menu.phase_start_time
        
        # ========================================================
        # フェーズ管理とシーケンス処理
        # ========================================================
        
        # フェーズ1: 全員2.7mまで移動（1秒）
        if mode_menu.greeting_phase == "move_up":
            move_duration = 1.0
            if phase_elapsed < move_duration:
                # イージング（easeInOutCubic）
                t = phase_elapsed / move_duration
                if t < 0.5:
                    eased_t = 4 * t * t * t
                else:
                    eased_t = 1 - pow(-2 * t + 2, 3) / 2
                
                # 全員を2.7mへ移動
                for ag in agents:
                    ag.z = ag.greeting_start_z + (vz(2.7) - ag.greeting_start_z) * eased_t
                    # 全照灯
                    ag.current_color = vector(0, 0, 0)
            else:
                # フェーズ完了
                for ag in agents:
                    ag.z = vz(2.7)
                mode_menu.greeting_phase = "wait_3sec"
                mode_menu.phase_start_time = current_time
                print("[舞台挨拶] フェーズ1完了: 全員2.7mに到達")
        
        # フェーズ2: 3秒待機
        elif mode_menu.greeting_phase == "wait_3sec":
            if phase_elapsed >= 3.0:
                mode_menu.greeting_phase = "id29_descend"
                mode_menu.phase_start_time = current_time
                print("[舞台挨拶] フェーズ2完了: 3秒待機終了")
        
        # フェーズ3: ID29が2.4mまで下降（2秒）
        elif mode_menu.greeting_phase == "id29_descend":
            descend_duration = 2.0
            if phase_elapsed < descend_duration:
                # イージング
                t = phase_elapsed / descend_duration
                if t < 0.5:
                    eased_t = 4 * t * t * t
                else:
                    eased_t = 1 - pow(-2 * t + 2, 3) / 2
                
                # ID29のみ下降
                for ag in agents:
                    if ag.node_id == 29:
                        ag.z = vz(2.7) - (vz(2.7) - vz(2.4)) * eased_t
                        # ダウンライトのフェードイン
                        # ag.downlight_brightness = t  # 線形で0→1.0
            else:
                # フェーズ完了
                for ag in agents:
                    if ag.node_id == 29:
                        ag.z = vz(2.4)
                        ag.downlight_brightness = 1.0
                mode_menu.greeting_phase = "id29_rotate"
                mode_menu.phase_start_time = current_time
                
                # 回転開始時刻を記録
                for ag in agents:
                    if ag.node_id == 29:
                        ag.greeting_rotation_start = current_time
                print("[舞台挨拶] フェーズ3完了: ID29が2.4mに到達")
        
        # フェーズ4: ID29が回転（4秒）
        elif mode_menu.greeting_phase == "id29_rotate":
            rotate_duration = 4.0
            if phase_elapsed < rotate_duration:
                for ag in agents:
                    if ag.node_id == 29:
                        # 1回転/秒で4秒 = 4回転 = 1440度
                        ag.yaw = (ag.greeting_start_yaw + 360 * phase_elapsed) % 360
                        ag.downlight_brightness = 1.0  # ダウンライトは常に点灯
                        # LED制御
                        if phase_elapsed < 0.5:
                            # 最初の0.5秒でフェードイン（イージング）
                            t = phase_elapsed / 0.5
                            t = 1 - pow(1 - t, 3)  # easeOutCubic
                            ag.greeting_led_brightness = t
                        elif phase_elapsed < rotate_duration - 0.5:
                            # 維持
                            ag.greeting_led_brightness = 1.0
                        else:
                            # 最後の0.5秒でフェードアウト
                            t = (phase_elapsed - (rotate_duration - 0.5)) / 0.5
                            ag.greeting_led_brightness = 1.0 - t
                        
                        # Hueの変化（2秒で0→1を繰り返す）
                        ag.greeting_hue = (phase_elapsed / 2.0) % 1.0
                        
                        # HSVからRGBへ変換して適用
                        r, g, b = colorsys.hsv_to_rgb(ag.greeting_hue, 1.0, ag.greeting_led_brightness)
                        ag.current_color = vector(r, g, b)
            else:
                # フェーズ完了
                for ag in agents:
                    if ag.node_id == 29:
                        ag.yaw = ag.greeting_start_yaw
                        ag.current_color = vector(0, 0, 0)  # 消灯
                mode_menu.greeting_phase = "others_spotlight"
                mode_menu.phase_start_time = current_time
                print("[舞台挨拶] フェーズ4完了: ID29の回転終了")
        
        # フェーズ5: 他のIDにスポットライト（0.05秒ごと）
        elif mode_menu.greeting_phase == "others_spotlight":
            # ID1から順に、ID29を飛ばして、0.05秒ごとにID46まで
            if current_time - mode_menu.last_spotlight_time >= 0.015:
                # 次のIDを探す
                while mode_menu.spotlight_index <= 46:
                    if mode_menu.spotlight_index != 29:
                        # 該当IDのエージェントを探してダウンライトを設定
                        for ag in agents:
                            if ag.node_id == mode_menu.spotlight_index:
                                ag.downlight_brightness = 0.02
                                break
                        print(f"[舞台挨拶] ダウンライト: ID{mode_menu.spotlight_index}")
                        mode_menu.last_spotlight_time = current_time
                        mode_menu.spotlight_index += 1
                        break
                    else:
                        mode_menu.spotlight_index += 1
                
                # 全て送信完了
                if mode_menu.spotlight_index > 46:
                    mode_menu.greeting_phase = "wait_2sec"
                    mode_menu.phase_start_time = current_time
                    print("[舞台挨拶] フェーズ5完了: 全スポットライト送信完了")
        
        # フェーズ6: 2秒待機
        elif mode_menu.greeting_phase == "wait_2sec":
            if phase_elapsed >= 2.0:
                mode_menu.greeting_phase = "id29_ascend"
                mode_menu.phase_start_time = current_time
                print("[舞台挨拶] フェーズ6完了: 2秒待機終了")
        
        # フェーズ7: ID29が2.7mまで戻る（2秒）
        elif mode_menu.greeting_phase == "id29_ascend":
            ascend_duration = 2.0
            if phase_elapsed < ascend_duration:
                # イージング
                t = phase_elapsed / ascend_duration
                if t < 0.5:
                    eased_t = 4 * t * t * t
                else:
                    eased_t = 1 - pow(-2 * t + 2, 3) / 2
                
                # ID29のみ上昇
                for ag in agents:
                    if ag.node_id == 29:
                        ag.z = vz(2.4) + (vz(2.7) - vz(2.4)) * eased_t
                        # ダウンライトのフェードアウト（1.0→0.1）
                        ag.downlight_brightness = 1.0 - 0.9 * t
            else:
                # フェーズ完了
                for ag in agents:
                    if ag.node_id == 29:
                        ag.z = vz(2.7)
                        ag.downlight_brightness = 0.1
                mode_menu.greeting_phase = "final_wait"
                mode_menu.phase_start_time = current_time
                print("[舞台挨拶] フェーズ7完了: ID29が2.7mに到達")
        
        # フェーズ8: 1.5秒待って全消灯
        elif mode_menu.greeting_phase == "final_wait":
            if phase_elapsed < 1.5:
                # 待機中（全員白色照明）
                for ag in agents:
                    if ag.node_id != 29:  # ID29は既に消灯
                        ag.current_color = vector(0, 0, 0)
            else:
                # 全消灯
                for ag in agents:
                    ag.current_color = vector(0, 0, 0)
                    ag.downlight_brightness = 0.0  # 全ダウンライトも消灯
                
                mode_menu.greeting_phase = "complete"
                print("[舞台挨拶] 完了: 全消灯")
        
        # ========================================================
        # ダウンライトの初期値設定
        # ========================================================
        # 各エージェントのダウンライト値を確実に設定
        for ag in agents:
            # downlight_brightnessが設定されていない場合は0.0を設定
            if not hasattr(ag, 'downlight_brightness'):
                ag.downlight_brightness = 0.0
        
        # ========================================================
        # ジオメトリ更新と表示
        # ========================================================
        for ag in agents:
            # 自律モード表示を更新（常にオフ）
            ag.autonomous_mode = False
            ag.update_autonomous_indicator()
            
            # ジオメトリ更新
            axis = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            ag.body.pos = ctr - axis/2
            ag.body.axis = axis
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            
            # LEDを筒と一緒に動かす
            u = axis.norm()
            for ld3, ld2, offset in ag.leds:
                ld3.pos = ctr + u * (agent_length * offset)
                ld2.pos = vector(
                    ag.x + u.x * (agent_length * offset),
                    ag.y + u.y * (agent_length * offset),
                    0
                )
            
            # 色を適用
            ag.body.color = ag.current_color
            for ld3, ld2, _ in ag.leds:
                ld3.color = ld2.color = ag.current_color
            
            # 描画 & MQTT 送信
            ag.display()
            send_queue.put(ag)

    # メインループの既存のelif文の後に追加：
    elif mode_menu.selected == "向き合うモード":
        # マニュアルモードの処理
        # process_manual_commands()
        # apply_manual_mode()

        # 表示更新
        for ag in agents:
            # 降下先(到着判定の基準)は筒ごとに1回だけ抽選
            if not hasattr(ag, 'facing_base_z'):
                ag.facing_base_z = random.uniform(facing_z_range[0], facing_z_range[1])
                ag.facing_arrived = False
            # 降下中は基準へ一直線。着いたら毎フレーム範囲内を引き直して、
            # ウィンチの速度制限が効いた分だけゆらゆら漂う (従来の上下動)
            if ag.facing_arrived:
                _ftgt = random.uniform(facing_z_range[0], facing_z_range[1])
            else:
                _ftgt = ag.facing_base_z
            _fdz = winch_max_speed_mps * dt
            ag.z += max(-_fdz, min(_fdz, _ftgt - ag.z))
            ag.z = max(minZ, min(maxZ, ag.z))
            # 一度着いたらラッチする (揺らぎで到着判定が外れて GridEye が点滅しないように)
            if not ag.facing_arrived and abs(ag.z - ag.facing_base_z) <= facing_arrive_margin_m:
                ag.facing_arrived = True
            # 降りきってから GridEye(自律モード)を有効化。pitch 90 も到着後だけ
            ag.autonomous_mode = ag.facing_arrived
            ag.pitch = 90.0 if ag.facing_arrived else facing_descend_pitch_deg
            ag.update_autonomous_indicator()
            # 黄色系の色。降下中は落として(既定は消灯)、到着して自律に入った瞬間に点く
            _fdim = 1.0 if ag.facing_arrived else facing_descend_dim
            ag.current_color.x = random.uniform(0.8, 0.83) * _fdim
            ag.current_color.y = random.uniform(0.53, 0.56) * _fdim
            ag.current_color.z = random.uniform(0.1, 0.13) * _fdim
            if not ag.facing_arrived:
                ag.downlight_brightness = 0.0   # ダウンライトも消しておく
            ag.display()
            update_downlight_display(ag)  # ← ダウンライト表示を更新
            send_queue.put(ag)

    # ─── ホタルモード ────────────────────────────────
    elif mode_menu.selected == "ホタルモード":
        # ========================================================
        # ホタルモードの初期化
        # ========================================================
        detect_radius = detect_radius_firefly
        
        if not hasattr(mode_menu, 'firefly_initialized') or not mode_menu.firefly_initialized:
            print(f"[ホタルモード] 初期化開始")
            mode_menu.firefly_initialized = True
            _firefly_sound_queue.clear()
            mode_menu.firefly_transition_start = sim_time
            mode_menu.firefly_transition_duration = 2.0
            
            for ag in agents:
                # 開始状態を保存
                ag.firefly_start_z = ag.z
                ag.firefly_start_yaw = ag.yaw
                ag.firefly_start_pitch = ag.pitch
                ag.firefly_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                
                # ホタル固有のパラメータを初期化
                period_factor = 1.0 + random.uniform(-firefly_period_variance, firefly_period_variance)
                ag.firefly_natural_period = firefly_base_period * period_factor
                ag.firefly_phase = random.random()
                ag.firefly_last_flash = -999.0
                ag.firefly_flashing = False
                ag.firefly_flash_start = -999.0
                ag.firefly_brightness = 0.0
                
                # 同期率（移動平均で滑らかに）
                ag.firefly_sync_rate = 0.5  # 初期値は中間
                ag.firefly_isolation = 0.0
                ag.firefly_phase_deviation = 0.0  # 全体平均位相からの偏差（0=一致, 1=正反対）
                ag.firefly_z_base_s = firefly_z_base  # 待機高さの平滑値をリセット (再突入時にトランジション先と揃える)
                
                # ★ 向き制御用の状態
                ag.firefly_turning = False           # 方向転換中フラグ
                ag.firefly_turn_start = -999.0       # 方向転換開始時刻
                ag.firefly_turn_target = ag.yaw      # 目標方向
                ag.firefly_turn_reason = ""          # 転換理由（デバッグ用）
                
                # 高さ・ノイズ用
                ag.firefly_z_phase = random.random() * 2 * math.pi
                ag.firefly_z_noise_offset = random.random() * 1000
                ag.firefly_yaw_noise_offset = random.random() * 1000
                
                print(f"  Agent {ag.node_id}: period={ag.firefly_natural_period:.2f}s")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "ホタルモード":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.ceiling_mode_initialized = False
            mode_menu.tenge_initialized = False
        
        # トランジション計算
        transition_elapsed = sim_time - getattr(mode_menu, 'firefly_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'firefly_transition_duration', 2.0))
        
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress * transition_progress * transition_progress
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        
        in_transition = transition_progress < 1.0
        
        # ========================================================
        # 視野角判定用のヘルパー関数
        # ========================================================
        def is_in_field_of_view(observer, target, fov_degrees):
            dx = target.x - observer.x
            dy = target.y - observer.y
            
            observer_dir_x = math.cos(math.radians(observer.yaw))
            observer_dir_y = math.sin(math.radians(observer.yaw))
            
            dist = math.hypot(dx, dy)
            if dist < 0.01:
                return True, 0.0
            
            target_dir_x = dx / dist
            target_dir_y = dy / dist
            
            dot = observer_dir_x * target_dir_x + observer_dir_y * target_dir_y
            dot = max(-1.0, min(1.0, dot))
            view_angle = math.degrees(math.acos(dot))  # ★ angle → view_angle に変更
            
            return view_angle <= fov_degrees / 2.0, view_angle  # ★ ここも変更
        
        # ========================================================
        # 全体平均位相からの偏差を計算
        # ========================================================
        if not in_transition:
            # 位相は循環値なので、sin/cosの平均で平均位相を求める
            sum_sin = sum(math.sin(ag.firefly_phase * 2 * math.pi) for ag in agents)
            sum_cos = sum(math.cos(ag.firefly_phase * 2 * math.pi) for ag in agents)
            n = len(agents)
            mean_angle = math.atan2(sum_sin / n, sum_cos / n)  # 平均位相（ラジアン）
            for ag in agents:
                ag_angle = ag.firefly_phase * 2 * math.pi
                diff = abs(ag_angle - mean_angle)
                if diff > math.pi:
                    diff = 2 * math.pi - diff
                # 0（完全一致）〜1（正反対）に正規化
                ag.firefly_phase_deviation = diff / math.pi

        # ========================================================
        # 近傍計算と同期率の更新
        # ========================================================
        if not in_transition:
            for ag in agents:
                neighbors_in_fov = []
                flashing_in_fov = 0
                total_in_fov = 0
                
                for other in agents:
                    if other is ag:
                        continue
                    dist = math.hypot(ag.x - other.x, ag.y - other.y)
                    
                    if dist < firefly_coupling_radius:
                        in_fov, view_angle = is_in_field_of_view(ag, other, firefly_fov_angle)
                        
                        if in_fov:
                            neighbors_in_fov.append((other, dist, view_angle))
                            total_in_fov += 1
                            
                            # 位相が近いかチェック（同期判定）
                            phase_diff = abs(other.firefly_phase - ag.firefly_phase)
                            if phase_diff > 0.5:
                                phase_diff = 1.0 - phase_diff
                            
                            # 位相差が0.15以内なら同期とみなす
                            if phase_diff < 0.15:
                                flashing_in_fov += 1
                
                ag.firefly_neighbors_in_fov = neighbors_in_fov
                
                # ★ 同期率の計算（視野内で同期している割合）
                if total_in_fov > 0:
                    raw_sync_rate = flashing_in_fov / total_in_fov
                else:
                    raw_sync_rate = 0.0  # 誰も見えない = 孤立
                
                # 移動平均で滑らかに更新
                ag.firefly_sync_rate = (ag.firefly_sync_rate * firefly_sync_memory + 
                                        raw_sync_rate * (1.0 - firefly_sync_memory))
                
                # 孤立度も更新（視野内の近傍数に基づく）
                if len(neighbors_in_fov) == 0:
                    ag.firefly_isolation = 1.0
                else:
                    min_dist = min(d for _, d, _ in neighbors_in_fov)
                    ag.firefly_isolation = min(1.0, min_dist / firefly_isolation_threshold)
        
        # ========================================================
        # 遅延キューから音のOSC送信
        # ========================================================
        while _firefly_sound_queue and _firefly_sound_queue[0][0] <= sim_time:
            _, osc_args = _firefly_sound_queue.pop(0)
            osc_client_max.send_message('/firefly_flash', osc_args)

        # ========================================================
        # 各エージェントの更新
        # ========================================================
        for ag in agents:
            # ========================================================
            # ★ 向き制御のロジック
            # ========================================================
            if not in_transition:
                # 方向転換中の処理
                if ag.firefly_turning:
                    turn_elapsed = sim_time - ag.firefly_turn_start
                    
                    if turn_elapsed < firefly_turn_duration:
                        # 目標方向に向かってイージング
                        dyaw = ((ag.firefly_turn_target - ag.yaw + 540) % 360) - 180
                        turn_speed = firefly_turn_speed * dt
                        
                        if abs(dyaw) < turn_speed:
                            ag.yaw = ag.firefly_turn_target
                        else:
                            ag.yaw += turn_speed if dyaw > 0 else -turn_speed
                        
                        ag.yaw = ag.yaw % 360.0
                    else:
                        # 方向転換完了
                        ag.firefly_turning = False
                        print(f"[ホタル] ID{ag.node_id} 方向転換完了 (理由: {ag.firefly_turn_reason})")
                
                else:
                    # 方向転換のトリガー判定
                    should_turn = False
                    turn_reason = ""
                    
                    # 条件1: 同期率が高すぎる → 群れから離脱したい
                    if ag.firefly_sync_rate > firefly_sync_high_threshold:
                        if random.random() < firefly_turn_probability:
                            should_turn = True
                            turn_reason = f"高同期離脱 (sync={ag.firefly_sync_rate:.2f})"
                    
                    # 条件2: 同期率が低すぎる → 群れを探したい
                    elif ag.firefly_sync_rate < firefly_sync_low_threshold:
                        if random.random() < firefly_turn_probability * 1.5:  # 孤立時は少し確率高め
                            should_turn = True
                            turn_reason = f"孤立探索 (sync={ag.firefly_sync_rate:.2f})"
                    
                    if should_turn:
                        ag.firefly_turning = True
                        ag.firefly_turn_start = sim_time
                        ag.firefly_turn_reason = turn_reason
                        
                        # 目標方向を決定
                        if ag.firefly_sync_rate > firefly_sync_high_threshold:
                            # 高同期時: 視野外の方向へ（群れから離れる）
                            # 現在の向きから90〜180度回転
                            turn_amount = random.uniform(90, 180) * random.choice([-1, 1])
                            ag.firefly_turn_target = (ag.yaw + turn_amount) % 360.0
                        else:
                            # 孤立時: ランダムな方向へ（群れを探す）
                            # または、最も近い他のホタルがいる方向へ
                            if hasattr(ag, 'firefly_neighbors_in_fov') and len(ag.firefly_neighbors_in_fov) > 0:
                                # 視野内に誰かいるなら、視野外を探す
                                turn_amount = random.uniform(60, 120) * random.choice([-1, 1])
                                ag.firefly_turn_target = (ag.yaw + turn_amount) % 360.0
                            else:
                                # 完全に孤立しているなら、ランダムに探す
                                ag.firefly_turn_target = random.uniform(0, 360)
                        
                        print(f"[ホタル] ID{ag.node_id} 方向転換開始: {turn_reason}, "
                              f"目標={ag.firefly_turn_target:.1f}°")
                    
                    else:
                        # 通常時: ゆるやかなランダム回転
                        yaw_noise = pnoise1(ag.firefly_yaw_noise_offset + sim_time * firefly_yaw_noise_scale)
                        ag.yaw += yaw_noise * firefly_yaw_wander_speed * dt
                        ag.yaw = ag.yaw % 360.0
            
            # ========================================================
            # 位相の更新
            # ========================================================
            if in_transition:
                pass
            else:
                phase_increment = dt / ag.firefly_natural_period
                
                # 孤立時の位相ドリフト
                if ag.firefly_isolation > 0.5:
                    drift = firefly_isolation_drift * ag.firefly_isolation * random.uniform(-1, 1)
                    phase_increment += drift
                
                # 視野内で発光中のホタルからの影響
                if hasattr(ag, 'firefly_neighbors_in_fov'):
                    for other, dist, view_angle in ag.firefly_neighbors_in_fov:
                        distance_factor = 1.0 - (dist / firefly_coupling_radius)
                        
                        # 視野の中心に近いほど影響が強い（視野角の半分で正規化）
                        angle_factor = 1.0 - (view_angle / (firefly_fov_angle / 2.0))
                        angle_factor = max(0.0, angle_factor)
                        
                        if other.firefly_flashing:
                            phase_diff = other.firefly_phase - ag.firefly_phase
                            if phase_diff > 0.5:
                                phase_diff -= 1.0
                            elif phase_diff < -0.5:
                                phase_diff += 1.0
                            
                            # 距離と角度の両方を考慮した結合
                            coupling = (firefly_coupling_strength * 
                                       distance_factor * 
                                       angle_factor * 
                                       firefly_phase_shift)
                            phase_increment += coupling * math.sin(2 * math.pi * phase_diff)
                
                ag.firefly_phase += phase_increment
                if ag.firefly_phase >= 1.0:
                    ag.firefly_phase -= 1.0
                    # デッドノードは光らない・鳴らない
                    if is_node_alive(ag.node_id):
                        ag.firefly_flashing = True
                        ag.firefly_flash_start = sim_time
                        ag.firefly_last_flash = sim_time

                        # ★ OSC送信を遅延キューに積む（光より200ms遅れて音）
                        _firefly_sound_queue.append((
                            sim_time + firefly_sound_delay,
                            [int(ag.node_id), *map(float, audio_xy(ag.x, ag.y)),
                             float(ag.z), float(ag.firefly_isolation)]
                        ))
                                     
                elif ag.firefly_phase < 0.0:
                    ag.firefly_phase += 1.0
            
            # ========================================================
            # 発光の輝度計算
            # ========================================================
            total_flash_duration = firefly_flash_rise + firefly_flash_hold + firefly_flash_decay
            
            if ag.firefly_flashing:
                flash_age = sim_time - ag.firefly_flash_start
                
                if flash_age < firefly_flash_rise:
                    t = flash_age / firefly_flash_rise
                    brightness = t * t
                elif flash_age < firefly_flash_rise + firefly_flash_hold:
                    brightness = 1.0
                elif flash_age < total_flash_duration:
                    t = (flash_age - firefly_flash_rise - firefly_flash_hold) / firefly_flash_decay
                    brightness = 1.0 - t * t
                else:
                    brightness = 0.0
                    ag.firefly_flashing = False
            else:
                brightness = 0.0
            
            if in_transition:
                brightness *= eased_progress * 0.3
            
            ag.firefly_brightness = brightness
            
            # ========================================================
            # 色の計算
            # ========================================================
            if in_transition:
                target_color = firefly_color_off
                ag.current_color = vector(
                    ag.firefly_start_color.x + (target_color.x - ag.firefly_start_color.x) * eased_progress,
                    ag.firefly_start_color.y + (target_color.y - ag.firefly_start_color.y) * eased_progress,
                    ag.firefly_start_color.z + (target_color.z - ag.firefly_start_color.z) * eased_progress
                )
            else:
                # 位相偏差に応じてRGBで青みを加える（揃ってる=黄色、ずれてる=青い）
                dev = ag.firefly_phase_deviation  # 0〜1
                on_color = vector(
                    firefly_color_on.x * (1.0 - dev * 0.5),   # R下げる
                    firefly_color_on.y * (1.0 - dev * 0.5),   # G下げる
                    min(1.0, firefly_color_on.z + dev * 0.7)   # B上げる
                )
                ag.current_color = vector(
                    firefly_color_off.x + (on_color.x - firefly_color_off.x) * brightness,
                    firefly_color_off.y + (on_color.y - firefly_color_off.y) * brightness,
                    firefly_color_off.z + (on_color.z - firefly_color_off.z) * brightness
                )
            
            # ========================================================
            # 高さの計算（発光位相に連動・上方向のみ）
            # phase=1.0で頂点（光る瞬間）、それ以外はベース付近
            # ========================================================
            if in_transition:
                ag.z = ag.firefly_start_z + (firefly_z_base - ag.firefly_start_z) * eased_progress
            else:
                # 0〜1の範囲: phase=1.0/0.0で1（頂点）、phase=0.5で0（ベース）
                z_lift = 0.5 + 0.5 * math.sin(ag.firefly_phase * 2 * math.pi - math.pi / 2)
                # Perlinノイズで微妙な揺らぎ
                z_noise = pnoise2(
                    ag.firefly_z_noise_offset + sim_time * firefly_z_noise_scale * 0.1,
                    ag.idx * 0.1
                )
                # 待機高さ: 位相偏差 (0=揃っている/緑 … 1=正反対/青) で synced〜unsynced を補間し、時定数で平滑化
                _dev = max(0.0, min(1.0, getattr(ag, 'firefly_phase_deviation', 0.5)))
                _base_target = firefly_z_base_synced + (firefly_z_base_unsynced - firefly_z_base_synced) * _dev
                if not hasattr(ag, 'firefly_z_base_s'):
                    ag.firefly_z_base_s = firefly_z_base
                ag.firefly_z_base_s += (_base_target - ag.firefly_z_base_s) * min(1.0, dt / firefly_z_base_smooth)
                _z_target = ag.firefly_z_base_s + z_lift * firefly_z_amplitude + z_noise * firefly_z_amplitude * 0.15
                # 位相シフト(光を見た時の +0.25 や発光時のリセット)で目標が飛ぶので、ウィンチ最大速度でスルー制限
                _dz_max = winch_max_speed_mps * dt
                ag.z = ag.z + max(-_dz_max, min(_dz_max, _z_target - ag.z))
                ag.z = max(minZ, min(maxZ, ag.z))
            
            # ========================================================
            # Pitchの計算
            # ========================================================
            if in_transition:
                ag.pitch = ag.firefly_start_pitch + (0 - ag.firefly_start_pitch) * eased_progress
            else:
                pitch_noise = pnoise2(
                    ag.firefly_z_noise_offset + 200 + sim_time * 0.03,
                    ag.idx * 0.15
                )
                ag.pitch += (pitch_noise * 5 - ag.pitch) * 0.05
                ag.pitch = max(-15, min(15, ag.pitch))
            
            ag.actual_pitch = ag.pitch
            
            # ========================================================
            # 観客検出
            # ========================================================
            closest = None
            min_dist = float('inf')
            for p in audiences:
                d = math.hypot(p.x - ag.x, p.y - ag.y)
                if d < 2.0 and d < min_dist:
                    in_fov, _ = is_in_field_of_view(ag, type('obj', (object,), {'x': p.x, 'y': p.y})(), firefly_fov_angle)
                    if in_fov:
                        min_dist = d
                        closest = p
            
            if closest and not in_transition:
                dx, dy = closest.x - ag.x, closest.y - ag.y
                dz = closest.height - ag.z
                target_yaw = math.degrees(math.atan2(dy, dx))
                target_pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
                target_pitch = max(-60, min(60, target_pitch))
                
                dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * 0.1
                ag.pitch += (target_pitch - ag.pitch) * 0.1
                
                ag.autonomous_mode = False
            else:
                ag.autonomous_mode = False
            
            ag.update_autonomous_indicator()
            
            # ========================================================
            # ジオメトリ更新
            # ========================================================
            axis = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            ag.body.pos = ctr - axis/2
            ag.body.axis = axis
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            
            u = axis.norm()
            for ld3, ld2, offset in ag.leds:
                ld3.pos = ctr + u * (agent_length * offset)
                ld2.pos = vector(
                    ag.x + u.x * (agent_length * offset),
                    ag.y + u.y * (agent_length * offset),
                    0
                )
            
            ag.body.color = ag.current_color
            for ld3, ld2, _ in ag.leds:
                ld3.color = ld2.color = ag.current_color
            
            ag.downlight_brightness = 0.0
            update_downlight_display(ag)
        
        # ========================================================
        # 統計情報（OSC送信）
        # ========================================================
        phases = [ag.firefly_phase for ag in agents]
        mean_cos = sum(math.cos(2 * math.pi * p) for p in phases) / len(phases)
        mean_sin = sum(math.sin(2 * math.pi * p) for p in phases) / len(phases)
        sync_degree = math.sqrt(mean_cos**2 + mean_sin**2)
        
        osc_client_max.send_message('/firefly_sync', sync_degree)
        
        flashing_count = sum(1 for ag in agents if ag.firefly_flashing)
        osc_client_max.send_message('/firefly_flash_count', flashing_count)
        
        # 方向転換中のホタル数
        turning_count = sum(1 for ag in agents if ag.firefly_turning)
        osc_client_max.send_message('/firefly_turning_count', turning_count)
        
        # デバッグログ
        if random.random() < 0.02:
            sync_rates = [ag.firefly_sync_rate for ag in agents]
            print(f"[ホタル] 同期度: {sync_degree:.2f}, "
                  f"個別sync: min={min(sync_rates):.2f} max={max(sync_rates):.2f}, "
                  f"転換中: {turning_count}")
        
        # ========================================================
        # 描画 & MQTT 送信
        # ========================================================
        for ag in agents:
            ag.display()
            send_queue.put(ag)

   # ─── 見えない蝶々モード ────────────────────────────────
    elif mode_menu.selected == "見えない蝶々モード":
        # ========================================================
        # 見えない蝶々モードの初期化
        # ========================================================
        detect_radius = detect_radius_butterfly
        
        if not hasattr(mode_menu, 'butterfly_initialized') or not mode_menu.butterfly_initialized:
            print(f"[見えない蝶々モード] 初期化開始")
            mode_menu.butterfly_initialized = True
            mode_menu.butterfly_transition_start = sim_time
            mode_menu.butterfly_transition_duration = 2.0

            # 注目する観客の初期化（最初は観客がいれば1人選択、いなければNone）
            if audiences:
                mode_menu.butterfly_target_audience = random.choice(audiences)
                print(f"  初期注目対象: 観客 ({mode_menu.butterfly_target_audience.x:.1f}, {mode_menu.butterfly_target_audience.y:.1f})")
            else:
                mode_menu.butterfly_target_audience = None
                print(f"  初期注目対象: 蝶")

            # 蝶のインスタンスを作成
            mode_menu.butterfly = InvisibleButterfly(centerX, centerY, span * 0.4)
            mode_menu.butterfly.set_visible(butterfly_visible)
            mode_menu.butterfly.initialize_timing(sim_time)
            
            # 各エージェントの開始状態を保存
            for ag in agents:
                ag.butterfly_start_z = ag.z
                ag.butterfly_start_yaw = ag.yaw
                ag.butterfly_start_pitch = ag.pitch
                ag.butterfly_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                
                # 逃げる方向（flying時用）
                ag.butterfly_escape_direction = 1 if random.random() > 0.5 else -1
                
                # スムーズな移動のためのターゲットZ
                ag.butterfly_current_target_z = ag.z
                
                # ★前回の状態を記憶（状態遷移検出用）
                ag.butterfly_prev_state = "flying"
                
                print(f"  Agent {ag.node_id}: z={ag.butterfly_start_z:.2f}")
        
        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "見えない蝶々モード":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.tenge_initialized = False
            mode_menu.ceiling_mode_initialized = False
            mode_menu.firefly_initialized = False
        
        # トランジション計算
        transition_elapsed = sim_time - getattr(mode_menu, 'butterfly_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'butterfly_transition_duration', 2.0))
        
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress * transition_progress * transition_progress
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        
        in_transition = transition_progress < 1.0
        
        # ========================================================
        # 蝶の更新
        # ========================================================
        butterfly = mode_menu.butterfly
        butterfly.update(sim_time, dt)
        bx, by, bz = butterfly.get_position()
        butterfly_state = butterfly.get_state()
        is_resting = butterfly.is_resting()
        
        # ========================================================
        # 各エージェントの更新
        # ========================================================
        for ag in agents:
            # 蝶との距離を計算
            dx = bx - ag.x
            dy = by - ag.y
            dz = bz - ag.z
            dist_xy = math.hypot(dx, dy)
            dist_3d = math.sqrt(dx*dx + dy*dy + dz*dz)
            
            # ========================================================
            # 向き（Yaw/Pitch）の計算 - 観客がいれば観客を、いなければ蝶を追跡
            # ========================================================
            # 注目すべきターゲットの座標を決定
            if hasattr(mode_menu, 'butterfly_target_audience') and mode_menu.butterfly_target_audience:
                # 観客がターゲット
                target_x = mode_menu.butterfly_target_audience.x
                target_y = mode_menu.butterfly_target_audience.y
                target_z = mode_menu.butterfly_target_audience.height
            else:
                # 蝶がターゲット
                target_x = bx
                target_y = by
                target_z = bz

            # ターゲットへの方向を計算
            dx_target = target_x - ag.x
            dy_target = target_y - ag.y
            dz_target = target_z - ag.z
            dist_xy_target = math.hypot(dx_target, dy_target)

            target_yaw = math.degrees(math.atan2(dy_target, dx_target))
            target_pitch = math.degrees(math.atan2(dz_target, dist_xy_target)) if dist_xy_target > 0.01 else 0
            target_pitch = max(-60, min(60, target_pitch))
            
            if in_transition:
                k = min(1.0, ease_speed * dt * eased_progress)
                ag.pitch = ag.butterfly_start_pitch + (target_pitch - ag.butterfly_start_pitch) * eased_progress
            else:
                # ★休憩中は少し速く追従（興味を持って見つめる感じ）
                track_speed = 3.0 if is_resting else 2.0
                k = min(1.0, ease_speed * dt * track_speed)
                dpitch = target_pitch - ag.pitch
                ag.pitch += dpitch * k
            
            dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
            ag.yaw += dyaw * k
            
            ag.actual_pitch = ag.pitch
            
            # ========================================================
            # Z軸の振る舞い（状態に応じて切り替え）
            # ========================================================
            if in_transition:
                # トランジション中は基準高さへ移動
                ag.z = ag.butterfly_start_z + (butterfly_base_z_flying - ag.butterfly_start_z) * eased_progress
                ag.butterfly_current_target_z = ag.z
            else:
                # ★状態遷移時の処理（全エージェントで同じ処理が繰り返されるので最初の1回だけ実行）
                if ag.butterfly_prev_state != butterfly_state:
                    if butterfly_state == "resting":
                        # 飛行→休憩: 逃げる方向をリセット
                        pass
                    elif butterfly_state == "flying" and ag.butterfly_prev_state == "resting":
                        # 休憩→飛行: 観客リストから1人をランダムに選択（全エージェント共通）
                        if ag.idx == 0:  # 最初のエージェントだけが選択を行う
                            if audiences:
                                mode_menu.butterfly_target_audience = random.choice(audiences)
                                print(f"\n[蝶々モード] 新しい注目対象を選択: 観客 ({mode_menu.butterfly_target_audience.x:.1f}, {mode_menu.butterfly_target_audience.y:.1f})")
                            else:
                                mode_menu.butterfly_target_audience = None
                                print(f"\n[蝶々モード] 観客なし、蝶を追跡")

                        # 逃げる方向を再設定
                        z_diff = ag.z - bz
                        ag.butterfly_escape_direction = 1 if z_diff > 0 else -1
                    ag.butterfly_prev_state = butterfly_state
                
                # 影響度の計算（距離に基づく、smoothstep）
                influence_radius = butterfly_funnel_radius if is_resting else butterfly_z_influence_radius
                
                if dist_xy < influence_radius:
                    t = dist_xy / influence_radius
                    influence = 1.0 - (t * t * (3.0 - 2.0 * t))
                else:
                    influence = 0.0
                
                if is_resting or butterfly_state == "landing":
                    # ========================================================
                    # 休憩中・着陸中: 逆円錐型に近づく
                    # ========================================================
                    # 半径1m以内 → 1.5m（最低点）
                    # 半径1m〜5m → 1.5m〜2.4m（段階的に高く）
                    # 半径5m以上 → 2.4m（最高点）
                    
                    if dist_xy <= butterfly_funnel_inner_radius:
                        # 内側（半径1m以内）: 最低点で固定
                        funnel_z = butterfly_funnel_min_z
                    elif dist_xy >= butterfly_funnel_radius:
                        # 外側（半径5m以上）: 最高点で固定
                        funnel_z = butterfly_funnel_max_z
                    else:
                        # 中間（半径1m〜5m）: より急な上昇カーブ
                        t = (dist_xy - butterfly_funnel_inner_radius) / (butterfly_funnel_radius - butterfly_funnel_inner_radius)
                        # ★easeOutQuadで早めに高くなる
                        t_curved = 1.0 - (1.0 - t) * (1.0 - t)
                        funnel_z = butterfly_funnel_min_z + (butterfly_funnel_max_z - butterfly_funnel_min_z) * t_curved
                    
                    target_z = funnel_z
                    
                    # 近いものほど強く・速く引き寄せる
                    if dist_xy <= butterfly_funnel_inner_radius:
                        ease_to_funnel = 0.05  # 内側は速めに
                    else:
                        ease_to_funnel = 0.02 + 0.02 * (1.0 - min(1.0, dist_xy / butterfly_funnel_radius))
                    
                    ag.butterfly_current_target_z += (target_z - ag.butterfly_current_target_z) * ease_to_funnel
                    
                else:
                    # ========================================================
                    # 飛行中・離陸中: 球体/ドーム型に距離を取る
                    # ========================================================
                    base_z = butterfly_base_z_flying
                    
                    # 逃げる方向の更新（ヒステリシス付き）
                    z_diff_from_butterfly = ag.z - bz
                    if abs(z_diff_from_butterfly) > 0.4:
                        ag.butterfly_escape_direction = 1 if z_diff_from_butterfly > 0 else -1
                    
                    # 逃げる量を計算
                    escape_amount = influence * butterfly_z_influence_strength_flying
                    target_z = base_z + ag.butterfly_escape_direction * escape_amount
                    
                    # ★離陸直後は素早く離れる
                    if butterfly_state == "taking_off":
                        ease_speed_repel = 0.06
                    else:
                        ease_speed_repel = 0.03
                    
                    ag.butterfly_current_target_z += (target_z - ag.butterfly_current_target_z) * ease_speed_repel
                
                # ★実際のZはさらにゆっくりターゲットに追従
                z_ease = 0.08
                ag.z += (ag.butterfly_current_target_z - ag.z) * z_ease
                
                # 範囲制限
                ag.z = max(minZ + 0.2, min(maxZ - 0.1, ag.z))
            
            # ========================================================
            # LED色の計算（状態と距離に基づく）
            # ========================================================
            dist_normalized = (dist_3d - butterfly_color_distance_near) / (butterfly_color_distance_far - butterfly_color_distance_near)
            dist_normalized = max(0.0, min(1.0, dist_normalized))
            
            # ★状態に応じた色を選択
            if is_resting:
                # 休憩中は温かみのある色
                color_near = butterfly_color_resting_near
                color_far = butterfly_color_resting_far
                # 近いほどより明るく（興味を持って見つめる感じ）
                brightness_boost = 0.2 * (1.0 - dist_normalized)
            else:
                # 飛行中は通常の色
                color_near = butterfly_color_near
                color_far = butterfly_color_far
                brightness_boost = 0.0
            
            target_color = vector(
                color_near.x + (color_far.x - color_near.x) * dist_normalized,
                color_near.y + (color_far.y - color_near.y) * dist_normalized,
                color_near.z + (color_far.z - color_near.z) * dist_normalized
            )
            
            brightness = butterfly_brightness_near + (butterfly_brightness_far - butterfly_brightness_near) * dist_normalized
            brightness = min(1.0, brightness + brightness_boost)
            
            final_color = target_color * brightness
            
            if in_transition:
                ag.current_color = vector(
                    ag.butterfly_start_color.x + (final_color.x - ag.butterfly_start_color.x) * eased_progress,
                    ag.butterfly_start_color.y + (final_color.y - ag.butterfly_start_color.y) * eased_progress,
                    ag.butterfly_start_color.z + (final_color.z - ag.butterfly_start_color.z) * eased_progress
                )
            else:
                # ★状態遷移時は少し速く色を変える
                color_ease = 0.15 if butterfly_state in ["landing", "taking_off"] else 0.1
                ag.current_color += (final_color - ag.current_color) * color_ease
            
            # ========================================================
            # 自律モード（観客検出は後回し）
            # ========================================================
            ag.autonomous_mode = False
            ag.update_autonomous_indicator()
            
            # ========================================================
            # ジオメトリ更新
            # ========================================================
            axis = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            ag.body.pos = ctr - axis/2
            ag.body.axis = axis
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            
            u = axis.norm()
            for ld3, ld2, offset in ag.leds:
                ld3.pos = ctr + u * (agent_length * offset)
                ld2.pos = vector(
                    ag.x + u.x * (agent_length * offset),
                    ag.y + u.y * (agent_length * offset),
                    0
                )
            
            ag.body.color = ag.current_color
            for ld3, ld2, _ in ag.leds:
                ld3.color = ld2.color = ag.current_color
            
            # ダウンライト（オフ）
            ag.downlight_brightness = 0.0
            update_downlight_display(ag)
        
        # ========================================================
        # OSC送信
        # ========================================================
        osc_client_max.send_message('/butterfly_pos', [*audio_xy(bx, by), bz])
        osc_client_max.send_message('/butterfly_state',
            0 if butterfly_state == "flying" else
            1 if butterfly_state == "landing" else
            2 if butterfly_state == "resting" else 3)

        # ========================================================
        # デバッグ: 休憩中の高さを表示（1秒ごとに最初の5体だけ）
        # ========================================================
        if butterfly_state == "resting" and int(sim_time) % 1 == 0 and sim_time - int(sim_time) < dt:
            print(f"\n[蝶々モード - 休憩中] 時刻: {sim_time:.1f}s")
            for i, ag in enumerate(agents[:5]):
                print(f"  Agent {ag.node_id}: z={ag.z:.3f}m, target_z={ag.butterfly_current_target_z:.3f}m")

        # ========================================================
        # 描画 & MQTT 送信
        # ========================================================
        for ag in agents:
            ag.display()
            send_queue.put(ag)
    # ─── The two of us モード ──────────────────────────────
    elif mode_menu.selected == "The two of us":
        detect_radius = 0.0

        # ============================================
        # 初期化
        # ============================================
        if not hasattr(mode_menu, 'twofus_initialized') or not mode_menu.twofus_initialized:
            print(f"[The two of us] 初期化開始")
            mode_menu.twofus_initialized = True
            mode_menu.twofus_transition_start = sim_time
            mode_menu.twofus_transition_duration = 2.0

            # 最初の2台をランダムに選ぶ（生存ノードのみ）
            alive = get_alive_node_ids()
            alive_indices = [i for i, ag in enumerate(agents) if is_node_alive(ag.node_id)]
            if len(alive_indices) < 2:
                alive_indices = list(range(len(agents)))  # fallback
            pair = random.sample(alive_indices, 2)
            mode_menu.twofus_active = pair          # [idx_a, idx_b]
            print(f"[The two of us] 生存ノード: {len(alive_indices)}/{len(agents)} "
                  f"(pair: {[agents[i].node_id for i in pair]})")
            # gathering(全員天井へ) → descending → interacting → farewell → swapping
            # twofus_wait_gather=False なら集合を待たずに最初の2台が降り始める (2026-09-24)
            mode_menu.twofus_phase = "gathering" if twofus_wait_gather else "descending"
            mode_menu.twofus_gather_start = sim_time
            mode_menu.twofus_swap_target = None      # 交代時の新しい相手idx

            # 交信タイマー
            mode_menu.twofus_interaction_end = 0.0
            # アクション管理（各筒独立）
            mode_menu.twofus_action_a = "face_each_other"
            mode_menu.twofus_action_b = "face_each_other"
            mode_menu.twofus_action_end_a = 0.0
            mode_menu.twofus_action_end_b = 0.0
            # 帰還速度
            mode_menu.twofus_return_speed = 1.0
            # 帰還するのはどちらか（0 or 1, activeリスト内のindex）
            mode_menu.twofus_leaving = 0

            # 各エージェントに固有色を割り当て（モード中ずっと保持）
            # 点滅周波数
            mode_menu.twofus_blink_freq_a = 1.0
            mode_menu.twofus_blink_freq_b = 1.0
            # 上下動用Perlinノイズオフセット（各筒独立）
            mode_menu.twofus_bob_offset_a = random.random() * 1000
            mode_menu.twofus_bob_offset_b = random.random() * 1000
            # 別れの演出
            mode_menu.twofus_farewell_phase = None   # None / "gaze" / "turn_away"
            mode_menu.twofus_farewell_start = 0.0
            # 片思い対応: A→Bへの想い、B→Aへの想い（独立）
            # 両極端に寄る分布（0か1に近い値が出やすい）
            mode_menu.twofus_affinity_a = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])
            mode_menu.twofus_affinity_b = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])

            for ag in agents:
                ag.twofus_start_z = ag.z
                ag.twofus_start_yaw = ag.yaw
                ag.twofus_start_pitch = ag.pitch
                ag.twofus_start_color = vector(ag.current_color.x, ag.current_color.y, ag.current_color.z)
                # 筒ごとの固有色（原色寄り、高彩度）
                _hue = random.random()
                _r, _g, _b = colorsys.hsv_to_rgb(_hue, random.uniform(0.85, 1.0), 1.0)
                ag.twofus_own_color = vector(_r, _g, _b)
                # 降りてくる高さの個体差 (IAMAS: 1.4〜2.0 のどこか)
                ag.twofus_z_off = random.uniform(0.0, twofus_z_off_max)

            print(f"  Active pair: {[agents[i].node_id for i in pair]}")

        # 他のモードの初期化フラグをリセット
        if hasattr(mode_menu, 'global_prev_mode') and mode_menu.global_prev_mode != "The two of us":
            mode_menu.fish_mode_initialized = False
            mode_menu.shimmer_initialized = False
            mode_menu.tenge_initialized = False
            mode_menu.ceiling_mode_initialized = False
            mode_menu.firefly_initialized = False
            mode_menu.butterfly_initialized = False

        # ============================================
        # トランジション
        # ============================================
        transition_elapsed = sim_time - getattr(mode_menu, 'twofus_transition_start', sim_time)
        transition_progress = min(1.0, transition_elapsed / getattr(mode_menu, 'twofus_transition_duration', 2.0))
        if transition_progress < 0.5:
            eased_progress = 4 * transition_progress ** 3
        else:
            eased_progress = 1 - pow(-2 * transition_progress + 2, 3) / 2
        in_transition = transition_progress < 1.0

        # ============================================
        # ヘルパー: アクション選択
        # ============================================
        def twofus_pick_action():
            actions = [
                "face_each_other",   # 向き合う
                "look_away",         # そっぽ向く
                "look_audience",     # 観客の方を見る
                "color_sync",        # 色を揃える
            ]
            return random.choice(actions)

        def twofus_random_freq(affinity_a, affinity_b):
            """片思い対応の点滅周波数。
            各自の相性が高いほど相手に寄った周波数を選ぶ。"""
            # 各自が好きな周波数帯を持つ
            base_a = random.uniform(0.3, 4.0)
            base_b = random.uniform(0.3, 4.0)
            # 相手への想いが強いほど相手のベースに寄る
            freq_a = base_a + (base_b - base_a) * affinity_a * 0.7
            freq_b = base_b + (base_a - base_b) * affinity_b * 0.7
            return max(0.2, freq_a), max(0.2, freq_b)

        # ============================================
        # ステートマシン
        # ============================================
        active = mode_menu.twofus_active
        ag_a = agents[active[0]]
        ag_b = agents[active[1]]

        # ── アクティブペアのデッド検出 → 生存ノードに差し替え ──
        _alive_now = get_alive_node_ids()
        _has_hb = len(_alive_now) > 0
        if _has_hb:
            a_dead = agents[active[0]].node_id not in _alive_now
            b_dead = agents[active[1]].node_id not in _alive_now
            if a_dead or b_dead:
                # 差し替え候補（現ペア＋swap_target以外の生存ノード）
                _exclude = set(active)
                if mode_menu.twofus_swap_target is not None:
                    _exclude.add(mode_menu.twofus_swap_target)
                _cands = [i for i in range(len(agents))
                          if i not in _exclude
                          and agents[i].node_id in _alive_now]
                if a_dead and b_dead:
                    # 両方デッド → 生存2台を新ペアに
                    if len(_cands) >= 2:
                        pair = random.sample(_cands, 2)
                        mode_menu.twofus_active = pair
                        mode_menu.twofus_phase = "descending"
                        mode_menu.twofus_swap_target = None
                        active = pair
                        ag_a = agents[active[0]]
                        ag_b = agents[active[1]]
                elif a_dead:
                    if _cands:
                        repl = random.choice(_cands)
                        mode_menu.twofus_active = [repl, active[1]]
                        mode_menu.twofus_phase = "descending"
                        mode_menu.twofus_swap_target = None
                        active = mode_menu.twofus_active
                        ag_a = agents[active[0]]
                elif b_dead:
                    if _cands:
                        repl = random.choice(_cands)
                        mode_menu.twofus_active = [active[0], repl]
                        mode_menu.twofus_phase = "descending"
                        mode_menu.twofus_swap_target = None
                        active = mode_menu.twofus_active
                        ag_b = agents[active[1]]
                # swap_target もデッドなら差し替え
                if mode_menu.twofus_swap_target is not None:
                    st = mode_menu.twofus_swap_target
                    if agents[st].node_id not in _alive_now:
                        _st_cands = [i for i in range(len(agents))
                                     if i not in set(mode_menu.twofus_active)
                                     and i != st
                                     and agents[i].node_id in _alive_now]
                        if _st_cands:
                            mode_menu.twofus_swap_target = random.choice(_st_cands)

        if not in_transition:
            phase = mode_menu.twofus_phase

            # --- gathering: 全員が天井に揃ってから最初の2台が降り始める (2026-09-09) ---
            if phase == "gathering":
                _all_up = all(ag.z >= twofus_mob_z - 0.05 for ag in agents)
                if _all_up or (sim_time - mode_menu.twofus_gather_start) > twofus_gather_timeout:
                    mode_menu.twofus_phase = "descending"
                    print(f"[The two of us] 全員天井に集合 ({'完了' if _all_up else 'タイムアウト'}) → 最初の2台が降下開始")

            # --- descending: 2台が降りてくる ---
            if phase == "descending":
                # 降下の床は上下動の目標 (bob_min〜bob_max+0.1) なので、その範囲に入れば到着とみなす
                _arrive_z = max(twofus_target_z, twofus_bob_max + 0.1) + 0.05
                arrived_a = ag_a.z <= _arrive_z + getattr(ag_a, 'twofus_z_off', 0.0)
                arrived_b = ag_b.z <= _arrive_z + getattr(ag_b, 'twofus_z_off', 0.0)
                if arrived_a and arrived_b:
                    mode_menu.twofus_phase = "interacting"
                    mode_menu.twofus_interaction_started = sim_time
                    mode_menu.twofus_interaction_end = sim_time + random.uniform(
                        twofus_interaction_dur_min, twofus_interaction_dur_max)
                    # 各筒独立のアクション
                    mode_menu.twofus_action_a = twofus_pick_action()
                    mode_menu.twofus_action_b = twofus_pick_action()
                    mode_menu.twofus_action_end_a = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    mode_menu.twofus_action_end_b = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    # 片思い: 各方向の相性（両極端に寄る）
                    mode_menu.twofus_affinity_a = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])
                    mode_menu.twofus_affinity_b = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])
                    fa, fb = twofus_random_freq(mode_menu.twofus_affinity_a, mode_menu.twofus_affinity_b)
                    mode_menu.twofus_blink_freq_a = fa
                    mode_menu.twofus_blink_freq_b = fb
                    print(f"[The two of us] 交信開始 "
                          f"(A→B={mode_menu.twofus_affinity_a:.2f}, "
                          f"B→A={mode_menu.twofus_affinity_b:.2f})")

            # --- interacting: 交信中 ---
            elif phase == "interacting":
                # A のアクション切り替え（独立タイマー）
                if sim_time >= mode_menu.twofus_action_end_a:
                    mode_menu.twofus_action_a = twofus_pick_action()
                    mode_menu.twofus_action_end_a = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    # Aの点滅更新
                    fa, _ = twofus_random_freq(mode_menu.twofus_affinity_a, mode_menu.twofus_affinity_b)
                    mode_menu.twofus_blink_freq_a = fa
                    print(f"[The two of us] A アクション: {mode_menu.twofus_action_a} "
                          f"(点滅={fa:.1f}Hz)")

                # B のアクション切り替え（独立タイマー）
                if sim_time >= mode_menu.twofus_action_end_b:
                    mode_menu.twofus_action_b = twofus_pick_action()
                    mode_menu.twofus_action_end_b = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    # Bの点滅更新
                    _, fb = twofus_random_freq(mode_menu.twofus_affinity_a, mode_menu.twofus_affinity_b)
                    mode_menu.twofus_blink_freq_b = fb
                    print(f"[The two of us] B アクション: {mode_menu.twofus_action_b} "
                          f"(点滅={fb:.1f}Hz)")

                # 交信終了 → 別れの演出へ
                if sim_time >= mode_menu.twofus_interaction_end:
                    mode_menu.twofus_phase = "farewell"
                    # 前からいた方(active[0])が帰る（farewell終了時に確定）
                    # 別れの演出: まず見つめ合う
                    mode_menu.twofus_farewell_phase = "gaze"
                    mode_menu.twofus_farewell_start = sim_time
                    # 別れ中はアクション固定
                    mode_menu.twofus_action_a = "farewell"
                    mode_menu.twofus_action_b = "farewell"
                    print(f"[The two of us] 別れの演出開始（見つめ合い）")

            # --- farewell: 別れのドラマ ---
            elif phase == "farewell":
                farewell_elapsed = sim_time - mode_menu.twofus_farewell_start
                farewell_progress = farewell_elapsed / twofus_farewell_dur

                if mode_menu.twofus_farewell_phase == "gaze":
                    # 前半: じっと見つめ合う（点滅が遅くなっていく）
                    if farewell_progress >= 0.5:
                        mode_menu.twofus_farewell_phase = "turn_away"
                        # 50%の確率でそっぽを向く or 見つめ続ける
                        mode_menu.twofus_farewell_look_away = random.random() < 0.6
                        print(f"[The two of us] 別れ後半: "
                              f"{'そっぽ' if mode_menu.twofus_farewell_look_away else '見つめ続ける'}")
                    # 点滅を徐々にゆっくりに
                    slow_factor = max(0.2, 1.0 - farewell_progress)
                    mode_menu.twofus_blink_freq_a = 1.0 * slow_factor
                    mode_menu.twofus_blink_freq_b = 1.0 * slow_factor

                if farewell_progress >= 1.0:
                    # 別れ終了 → swapping へ
                    mode_menu.twofus_phase = "swapping"
                    # 固有色をブレンド後の色でアップデート（交流の痕跡）
                    for ab_idx in [0, 1]:
                        ab_ag = agents[active[ab_idx]]
                        ab_partner = agents[active[1 - ab_idx]]
                        ab_aff = mode_menu.twofus_affinity_a if ab_idx == 0 else mode_menu.twofus_affinity_b
                        ab_blend = (ab_aff - 0.5) * 2.0 * 0.8
                        new_c = ab_ag.twofus_own_color + \
                            (ab_partner.twofus_own_color - ab_ag.twofus_own_color) * ab_blend
                        ab_ag.twofus_own_color = vector(
                            max(0.0, min(1.0, new_c.x)),
                            max(0.0, min(1.0, new_c.y)),
                            max(0.0, min(1.0, new_c.z)))
                    # 常に前からいた方（active[0]）が帰る、新しく来た方（active[1]）が残る
                    mode_menu.twofus_leaving = 0
                    mode_menu.twofus_return_speed = random.uniform(
                        twofus_return_speed_min, twofus_return_speed_max)
                    # 戸惑い: 帰路の途中(上昇量 0.3〜1.5 m の地点)で 1〜2 回、少し下がって止まる
                    mode_menu.twofus_return_events = []
                    if random.random() < twofus_hesitate_prob:
                        _rise_total = twofus_mob_z - agents[active[0]].z
                        _n_ev = random.choice([1, 1, 2])
                        _marks = sorted(random.uniform(0.15, 0.65) * _rise_total for _ in range(_n_ev))
                        mode_menu.twofus_return_events = [
                            {"at_rise": m, "dip": random.uniform(*twofus_hesitate_dip_m),
                             "pause": random.uniform(*twofus_hesitate_pause_s), "state": "pending", "t0": 0.0, "z0": 0.0}
                            for m in _marks]
                    mode_menu.twofus_return_start_z = agents[active[0]].z
                    print(f"[The two of us] 帰還: {'戸惑い×%d' % len(mode_menu.twofus_return_events) if mode_menu.twofus_return_events else 'まっすぐ'}")
                    # 次の相手を選ぶ（生存ノードのみ）
                    candidates = [i for i in range(len(agents))
                                  if i != active[0] and i != active[1]
                                  and is_node_alive(agents[i].node_id)]
                    if not candidates:  # fallback: 全ノードから選ぶ
                        candidates = [i for i in range(len(agents))
                                      if i != active[0] and i != active[1]]
                    mode_menu.twofus_swap_target = random.choice(candidates)
                    mode_menu.twofus_blink_freq_new = random.uniform(0.3, 4.0)   # 新入りの降下中の点滅 (交信開始で新ペアの周波数に切替)
                    agents[mode_menu.twofus_swap_target].twofus_new_arrived = False
                    mode_menu.twofus_blink_freq_leave = random.uniform(0.3, 1.5)   # 帰る側の明滅 (ゆっくりめ)
                    # 残る側(active[1]=B)は別れで遅くなった点滅(0.2Hz)のままだと固まって見えるので戻す (2026-09-24)
                    mode_menu.twofus_blink_freq_b = random.uniform(0.5, 2.5)
                    mode_menu.twofus_farewell_phase = None
                    print(f"[The two of us] 交代開始: "
                          f"帰還={agents[active[mode_menu.twofus_leaving]].node_id} "
                          f"(速度={mode_menu.twofus_return_speed:.1f}m/s), "
                          f"新={agents[mode_menu.twofus_swap_target].node_id}")

            # --- swapping: 1台帰還 + 1台新規降下 ---
            elif phase == "swapping":
                leaving_idx = active[mode_menu.twofus_leaving]
                staying_idx = active[1 - mode_menu.twofus_leaving]
                new_idx = mode_menu.twofus_swap_target
                ag_leaving = agents[leaving_idx]
                ag_new = agents[new_idx]

                # 帰還完了 & 新規到着を判定
                left_done = ag_leaving.z >= twofus_mob_z - 0.05
                new_arrived = getattr(ag_new, 'twofus_new_arrived', False) or ag_new.z <= twofus_target_z + getattr(ag_new, 'twofus_z_off', 0.0) + 0.05

                if left_done and new_arrived:
                    # ペア更新
                    mode_menu.twofus_active = [staying_idx, new_idx]
                    mode_menu.twofus_phase = "interacting"
                    mode_menu.twofus_interaction_started = sim_time
                    mode_menu.twofus_interaction_end = sim_time + random.uniform(
                        twofus_interaction_dur_min, twofus_interaction_dur_max)
                    mode_menu.twofus_action_a = twofus_pick_action()
                    mode_menu.twofus_action_b = twofus_pick_action()
                    mode_menu.twofus_action_end_a = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    mode_menu.twofus_action_end_b = sim_time + random.uniform(
                        twofus_action_dur_min, twofus_action_dur_max)
                    # 固有色は各筒が持っているのでそのまま
                    # 片思い: 新ペアの相性（両極端に寄る）
                    mode_menu.twofus_affinity_a = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])
                    mode_menu.twofus_affinity_b = random.choice([random.uniform(0.0, 0.25), random.uniform(0.75, 1.0)])
                    fa, fb = twofus_random_freq(mode_menu.twofus_affinity_a, mode_menu.twofus_affinity_b)
                    mode_menu.twofus_blink_freq_a = fa
                    mode_menu.twofus_blink_freq_b = fb
                    print(f"[The two of us] 新ペア交信開始: "
                          f"{[agents[i].node_id for i in mode_menu.twofus_active]} "
                          f"(A→B={mode_menu.twofus_affinity_a:.2f}, "
                          f"B→A={mode_menu.twofus_affinity_b:.2f})")

        # ============================================
        # エージェント更新
        # ============================================
        active = mode_menu.twofus_active
        phase = mode_menu.twofus_phase

        # 別れ演出中かどうか
        is_farewell = (phase == "farewell")
        farewell_sub = getattr(mode_menu, 'twofus_farewell_phase', None)
        farewell_look_away = getattr(mode_menu, 'twofus_farewell_look_away', False)

        for idx, ag in enumerate(agents):
            _z_prev = ag.z   # スルー制限用 (ウィンチ最大速度)
            is_active_a = (idx == active[0])
            is_active_b = (idx == active[1])
            is_new = (phase == "swapping" and idx == mode_menu.twofus_swap_target)
            is_leaving = (phase == "swapping" and idx == active[mode_menu.twofus_leaving])
            is_the_one_leaving = (idx == active[mode_menu.twofus_leaving])
            _gathering = (mode_menu.twofus_phase == "gathering")   # 集合中はアクティブ2台もモブ扱い (天井へ、消灯)

            if in_transition:
                # --- トランジション中: 元の位置からターゲットへイージング ---
                if (is_active_a or is_active_b) and not _gathering:
                    target_z = twofus_target_z + getattr(ag, 'twofus_z_off', 0.0)
                else:
                    target_z = twofus_mob_z
                ag.z = ag.twofus_start_z + (target_z - ag.twofus_start_z) * eased_progress
                # 色フェード
                if (is_active_a or is_active_b) and not _gathering:
                    tc = ag.twofus_own_color
                else:
                    tc = vector(0, 0, 0)
                ag.current_color = vector(
                    ag.twofus_start_color.x + (tc.x - ag.twofus_start_color.x) * eased_progress,
                    ag.twofus_start_color.y + (tc.y - ag.twofus_start_color.y) * eased_progress,
                    ag.twofus_start_color.z + (tc.z - ag.twofus_start_color.z) * eased_progress)
                ag.pitch += (0.0 - ag.pitch) * 0.1

            elif is_leaving:
                # --- 帰還中: 上昇 (戸惑いイベントがあれば途中で少し下がって止まる) ---
                _ev = None
                for _e in getattr(mode_menu, 'twofus_return_events', []):
                    if _e["state"] != "done":
                        _ev = _e
                        break
                _risen = ag.z - getattr(mode_menu, 'twofus_return_start_z', ag.z)
                if _ev is not None and _ev["state"] == "pending" and _risen >= _ev["at_rise"]:
                    _ev["state"] = "dipping"; _ev["z0"] = ag.z
                if _ev is not None and _ev["state"] == "dipping":
                    ag.z = ag.z - mode_menu.twofus_return_speed * dt          # 相手の方へ戻りかける
                    if ag.z <= _ev["z0"] - _ev["dip"]:
                        _ev["state"] = "pausing"; _ev["t0"] = sim_time
                elif _ev is not None and _ev["state"] == "pausing":
                    if sim_time - _ev["t0"] >= _ev["pause"]:                 # 止まって迷う
                        _ev["state"] = "done"
                else:
                    ag.z = min(twofus_mob_z, ag.z + mode_menu.twofus_return_speed * dt)
                # 上昇するにつれフェードアウト
                fade = max(0.0, 1.0 - (ag.z - twofus_target_z) / (twofus_mob_z - twofus_target_z))
                base_c = ag.twofus_own_color
                # 帰還中も明滅 (2026-09-24)
                blink = (math.sin(sim_time * 2 * math.pi * getattr(mode_menu, 'twofus_blink_freq_leave', 1.0)) + 1.0) / 2.0
                ag.current_color = base_c * fade * (0.2 + 0.8 * blink)
                # 帰還中もパートナーの方を見る（名残惜しさ）
                partner_idx = active[1 - mode_menu.twofus_leaving]
                partner = agents[partner_idx]
                target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * 2.0 * dt
                # ピッチ: パートナーを見下ろす/見上げる
                dz = partner.z - ag.z
                dist_h = math.hypot(partner.x - ag.x, partner.y - ag.y)
                target_pitch = math.degrees(math.atan2(dz, max(0.1, dist_h)))
                ag.pitch += (max(-60, min(60, target_pitch)) - ag.pitch) * 0.1

            elif is_new:
                # --- 新規: 降下中 → 到着後は相手の帰還を待ちながら上下にゆらぐ (2026-09-24: 凍って見えないように) ---
                _off = ag.node_id * 13.7
                if not getattr(ag, 'twofus_new_arrived', False):
                    _zoff = getattr(ag, 'twofus_z_off', 0.0)
                    ag.z = twofus_descend_step(ag, twofus_target_z + _zoff, sim_time, dt)
                    if ag.z <= twofus_target_z + _zoff + 0.05:
                        ag.twofus_new_arrived = True
                    # 降下するにつれフェードイン
                    fade = max(0.0, 1.0 - (ag.z - twofus_target_z) / (twofus_mob_z - twofus_target_z))
                else:
                    ag.twofus_desc_nom = None
                    _bv = (pnoise2(sim_time * 0.15 + _off, _off * 0.7)
                           + pnoise2(sim_time * 0.6 + _off + 500, _off * 0.3) * 0.3 + 1.0) / 2.0
                    _bt = twofus_bob_min + (twofus_bob_max - twofus_bob_min) * max(0.0, min(1.0, _bv)) + getattr(ag, 'twofus_z_off', 0.0)
                    ag.z += (_bt - ag.z) * 0.08
                    fade = 1.0
                # 降下中・到着後に相手の帰還を待つ間も明滅する
                blink = (math.sin(sim_time * 2 * math.pi * getattr(mode_menu, 'twofus_blink_freq_new', 1.0)) + 1.0) / 2.0
                ag.current_color = ag.twofus_own_color * fade * (0.2 + 0.8 * blink)
                # 降下中、待っている相手の方を向く (視線は少し揺らす)
                staying_idx = active[1 - mode_menu.twofus_leaving]
                partner = agents[staying_idx]
                target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x)) \
                    + 25.0 * pnoise1(sim_time * 0.3 + _off)
                dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                ag.yaw += dyaw * 2.0 * dt
                dz = partner.z - ag.z
                dist_h = math.hypot(partner.x - ag.x, partner.y - ag.y)
                target_pitch = math.degrees(math.atan2(dz, max(0.1, dist_h)))
                ag.pitch += (max(-60, min(60, target_pitch)) - ag.pitch) * 0.1

            elif (is_active_a or is_active_b) and not _gathering:
                # --- アクティブ: 交信中 or 別れ中 ---

                # パートナー情報
                partner_idx = active[1] if is_active_a else active[0]
                partner = agents[partner_idx]
                dist_h = math.hypot(partner.x - ag.x, partner.y - ag.y)
                dz = partner.z - ag.z

                # この筒のアクション（各自独立）
                my_action = mode_menu.twofus_action_a if is_active_a else mode_menu.twofus_action_b
                # この筒の相性（相手への想い）
                my_affinity = mode_menu.twofus_affinity_a if is_active_a else mode_menu.twofus_affinity_b
                # 固有色と相手の色
                my_color = ag.twofus_own_color
                partner_color = agents[partner_idx].twofus_own_color
                blink_freq = mode_menu.twofus_blink_freq_a if is_active_a else mode_menu.twofus_blink_freq_b

                # --- 上下動: Perlinノイズ + 相性による上下関係 ---
                bob_offset = mode_menu.twofus_bob_offset_a if is_active_a else mode_menu.twofus_bob_offset_b
                bob_slow = pnoise2(sim_time * 0.15 + bob_offset, bob_offset * 0.7)
                bob_fast = pnoise2(sim_time * 0.6 + bob_offset + 500, bob_offset * 0.3) * 0.3
                bob_val = (bob_slow + bob_fast + 1.0) / 2.0
                bob_val = max(0.0, min(1.0, bob_val))
                # 相性差で上下の偏り: 相手への想いが強い方が下がる（見上げる）
                partner_affinity = mode_menu.twofus_affinity_b if is_active_a else mode_menu.twofus_affinity_a
                dominance = (my_affinity - partner_affinity)
                bob_bias = -dominance * 0.15
                _zoff = getattr(ag, 'twofus_z_off', 0.0)
                bob_target_z = twofus_bob_min + (twofus_bob_max - twofus_bob_min) * bob_val + bob_bias + _zoff
                bob_target_z = max(twofus_bob_min - 0.1 + _zoff, min(twofus_bob_max + 0.1 + _zoff, bob_target_z))

                if phase == "descending":
                    ag.z = twofus_descend_step(ag, bob_target_z, sim_time, dt)
                else:
                    ag.twofus_desc_nom = None   # 降下終了: 次の降下用に状態をリセット
                    ag.z += (bob_target_z - ag.z) * 0.08

                # --- 色: 時間をかけて相手の色に影響されていく ---
                # 交信の進行度（0→1）
                interaction_total = mode_menu.twofus_interaction_end - \
                    getattr(mode_menu, 'twofus_interaction_started', mode_menu.twofus_interaction_end - 10.0)
                if interaction_total > 0.1:
                    color_progress = min(1.0, (sim_time - getattr(mode_menu, 'twofus_interaction_started', sim_time)) / interaction_total)
                else:
                    color_progress = 0.0
                # 行ったり来たりの揺らぎ（Perlinノイズ）を乗せつつ全体的に進む
                color_wobble = pnoise2(sim_time * 0.4 + bob_offset * 1.3, bob_offset * 0.5) * 0.3
                color_t = max(0.0, min(1.0, color_progress + color_wobble * (1.0 - color_progress)))
                # 最終ブレンド量 = affinity * 0.5、それに向かって color_t で進む
                # affinity > 0.5 → 相手に寄る、< 0.5 → 相手と反対方向へ
                blend_factor = (my_affinity - 0.5) * 2.0 * 0.8  # -0.8 〜 +0.8
                blend_amount = color_t * blend_factor
                blended_color = my_color + (partner_color - my_color) * blend_amount
                # 反発で範囲外に出たら clamp
                blended_color = vector(
                    max(0.0, min(1.0, blended_color.x)),
                    max(0.0, min(1.0, blended_color.y)),
                    max(0.0, min(1.0, blended_color.z)))

                # --- 向き制御（yaw & pitch） ---
                # 交代中の残る側: 降りてくる新入りを目で追う (2026-09-24: 固まって見えないように)
                if phase == "swapping" and mode_menu.twofus_swap_target is not None:
                    partner = agents[mode_menu.twofus_swap_target]
                    dist_h = math.hypot(partner.x - ag.x, partner.y - ag.y)
                    dz = partner.z - ag.z
                    target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x)) \
                        + 20.0 * pnoise1(sim_time * 0.3 + bob_offset)
                    dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 2.0 * dt
                elif is_farewell:
                    # 別れの演出
                    if farewell_sub == "gaze":
                        target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                    elif farewell_sub == "turn_away" and farewell_look_away:
                        if is_the_one_leaving:
                            target_yaw = math.degrees(math.atan2(ag.y - partner.y, ag.x - partner.x))
                        else:
                            target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                    else:
                        target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                    dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 2.0 * dt
                elif my_action == "face_each_other":
                    target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                    dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 3.0 * dt
                elif my_action == "look_away":
                    away_yaw = math.degrees(math.atan2(ag.y - partner.y, ag.x - partner.x))
                    dyaw = ((away_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 3.0 * dt
                elif my_action == "look_audience":
                    if audiences:
                        closest = min(audiences, key=lambda p: math.hypot(p.x - ag.x, p.y - ag.y))
                        target_yaw = math.degrees(math.atan2(closest.y - ag.y, closest.x - ag.x))
                    else:
                        if not hasattr(ag, 'twofus_random_yaw'):
                            ag.twofus_random_yaw = random.uniform(0, 360)
                        target_yaw = ag.twofus_random_yaw
                    dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 3.0 * dt
                elif my_action == "color_sync":
                    # color_sync中は相手の方を向く
                    target_yaw = math.degrees(math.atan2(partner.y - ag.y, partner.x - ag.x))
                    dyaw = ((target_yaw - ag.yaw + 540) % 360) - 180
                    ag.yaw += dyaw * 3.0 * dt

                # --- ピッチ: パートナーの方を向く ---
                target_pitch = math.degrees(math.atan2(dz, max(0.1, dist_h)))
                ag.pitch += (max(-60, min(60, target_pitch)) - ag.pitch) * 0.08

                # --- 点滅 ---
                blink = (math.sin(sim_time * 2 * math.pi * blink_freq) + 1.0) / 2.0
                ag.current_color = blended_color * (0.2 + 0.8 * blink)

            else:
                # --- モブ: 天井に待機、消灯 ---
                ag.twofus_desc_nom = None
                ag.z += (twofus_mob_z - ag.z) * 0.1
                ag.current_color = vector(0, 0, 0)
                ag.pitch += (0.0 - ag.pitch) * 0.1

            # ウィンチ最大速度でスルー制限 (降下・上下動・帰還・トランジションすべて)
            _dz_max = winch_max_speed_mps * dt
            ag.z = _z_prev + max(-_dz_max, min(_dz_max, ag.z - _z_prev))
            # z clamp
            ag.z = max(minZ, min(maxZ, ag.z))

            # モブのpitch以外はすでに上で設定済み
            ag.autonomous_mode = False

            # 3D描画更新
            ax = ag.compute_axis() * agent_length
            ctr = vector(ag.x, ag.y, ag.z)
            ag.body.pos = ctr - ax / 2
            ag.body.axis = ax
            ag.cable.pos = ctr
            ag.cable.axis = vector(0, 0, maxZ - ag.z)
            u = ax.norm()
            for ld3, ld2, t_offset in ag.leds:
                ld3.pos = ctr + u * (agent_length * t_offset)
                ld2.pos = vector(ag.x + u.x * agent_length * t_offset,
                                 ag.y + u.y * agent_length * t_offset, 0)
            ag.body.color = ag.current_color
            for ld3, ld2, _ in ag.leds:
                ld3.color = ld2.color = ag.current_color

            # ダウンライト（オフ）
            ag.downlight_brightness = 0.0
            update_downlight_display(ag)

        # ========================================================
        # OSC送信（Max/MSPへ）
        # ========================================================
        # 各筒の高さ・明滅・色を送信（高さ→音量、明滅→ビブラート、RGB→音色）
        # イントロ(トランジション+全員が天井に集合するまで)は全筒 無音(0)で送る。
        # 前シーンの色が残っていて低い位置の筒が一斉に鳴るのを防ぐ (2026-09-24)
        _twofus_mute = in_transition or mode_menu.twofus_phase == "gathering"
        for ag in agents:
            # 高さを正規化: ceiling(2.8m)=0.0, target(2.0m)=1.0, それ以下も1.0
            z_norm = max(0.0, min(1.0, (maxZ - ag.z) / (maxZ - twofus_target_z)))
            # 明滅の明るさ（0〜1）
            brightness = max(0.0, min(1.0, mag(ag.current_color)))
            if _twofus_mute:
                z_norm = 0.0
                brightness = 0.0
            # RGB正規化（色の方向を抽出、合計1.0になるように）
            r_raw = max(0.0, ag.current_color.x)
            g_raw = max(0.0, ag.current_color.y)
            b_raw = max(0.0, ag.current_color.z)
            rgb_sum = r_raw + g_raw + b_raw
            if rgb_sum > 0.001:
                r_norm = r_raw / rgb_sum
                g_norm = g_raw / rgb_sum
                b_norm = b_raw / rgb_sum
            else:
                r_norm = g_norm = b_norm = 0.333
            osc_client_max.send_message('/twofus/tube', [
                int(ag.node_id),
                float(z_norm),        # 音量（0=天井で無音, 1=下で最大）
                float(brightness),    # 明滅値（ビブラート用）
                float(r_norm),        # 赤比率（rect~ PWM音色）
                float(g_norm),        # 緑比率（FM合成音色）
                float(b_norm),        # 青比率（sine音色）
            ])

        # フェーズ情報（0=descending, 1=interacting, 2=farewell, 3=swapping）
        phase_map = {"gathering": 0, "descending": 0, "interacting": 1, "farewell": 2, "swapping": 3}   # gathering は Max には descending と同じ 0 で送る
        phase_int = phase_map.get(phase, 0)
        osc_client_max.send_message('/twofus/phase', int(phase_int))

        # アクティブペア情報
        osc_client_max.send_message('/twofus/pair', [
            int(agents[active[0]].node_id),
            int(agents[active[1]].node_id),
            float(mode_menu.twofus_affinity_a),
            float(mode_menu.twofus_affinity_b),
        ])

        # 描画 & MQTT 送信
        for ag in agents:
            ag.display()
            send_queue.put(ag)

    # メインループの既存のelif文の後に追加：
    elif mode_menu.selected == "陣取りモード" and TERRITORY_AVAILABLE:
        # ========================================================
        # 陣取りモード: 意見ダイナミクス+視線+疲弊+争点転換 (territory/)
        # モデル本体は territory/territory_test_sender.py の Territory クラス。
        # 音響は territory_engine.scd (SC, port 57120) へOSC送信(無くても動く)。
        # ========================================================
        if not hasattr(mode_menu, 'territory_initialized') or not mode_menu.territory_initialized:
            print("[陣取りモード] 初期化開始")
            mode_menu.territory_initialized = True
            mode_menu.territory_model = TerritoryModel([(ag.x, ag.y) for ag in agents])
            mode_menu.territory_frame = 0
            mode_menu.territory_active = True
            try:
                mode_menu.territory_client = TerritoryClient()
                mode_menu.territory_client.scene(True)
            except Exception as e:
                print(f"[陣取りモード] 音響なしで続行: {e}")
                mode_menu.territory_client = None
            for ag in agents:
                ag.terr_disp_col = None
                ag.autonomous_mode = False
            print(f"[陣取りモード] {len(agents)}体で開始 (自動転換ON)")

        terr = mode_menu.territory_model
        tclient = mode_menu.territory_client

        # ── モデルを1ステップ進めて音響へ送信 ──
        terr_ticks, terr_auto_shifted = terr.step(dt)
        terr_says = terr.utterances()
        if terr_auto_shifted:
            print(f"[陣取りモード] 自動転換 (通算{terr.shift_count}回)  R={terr.R:.2f} C={terr.C:.2f}")
        if terr.melt_fired:
            print(f"[陣取りモード] 前線溶解  camps={terr.camps} R={terr.R:.2f} C={terr.C:.2f}")
        if terr.phase_event == 'crystallize':
            print(f"[陣取りモード] 結晶化: {terr.camps}陣営に割れた")
        elif terr.phase_event == 'dissolve':
            print("[陣取りモード] 溶解: 陣営がほどけてカオスへ")
        for _ci, _a, _b in terr.converts:
            print(f"[陣取りモード] 寝返り: 筒{_ci+1}が相手陣営へ")
        if terr.prov_event:
            _pk, _pi = terr.prov_event
            print(f"[陣取りモード] {'挑発: 筒%dが突出' % (_pi+1) if _pk=='lunge' else '寝返り: 筒%dが転向' % (_pi+1)}")
        if terr.schism_event:
            _se = terr.schism_event
            if _se[0] == 'begin':
                print(f"[陣取りモード] 派閥形成: 多数派{_se[1]}体の内部に亀裂")
            elif _se[0] == 'grumble':
                print(f"[陣取りモード] 小派閥: {_se[1]}体の党内に不満がくすぶる")
            elif _se[0] == 'secede':
                print("[陣取りモード] 離脱: 新党結成、争点が置き換わった")
            elif _se[0] == 'settle':
                print("[陣取りモード] 小派閥は収まった")
            else:
                print("[陣取りモード] 分裂回避: 党は結束を取り戻した")
        if tclient is not None:
            try:
                if terr_auto_shifted:
                    tclient.shift(True)
                if terr.melt_fired:
                    tclient.melt()
                for _li in terr.lands:
                    tclient.land(_li, terr.op_unwrap[_li])   # 底に着いた瞬間: ドン
                if terr.phase_event == 'crystallize':
                    _pcs = terr.camp_pcs()
                    if _pcs:
                        tclient.braam(*_pcs)   # 結晶化の瞬間: ドゥーン (2陣営の音高)
                elif terr.phase_event == 'dissolve':
                    tclient.melt()        # 溶解: 境界が液状化する音
                if terr.schism_event:
                    if terr.schism_event[0] in ('begin', 'grumble'):
                        tclient.split(0)
                    elif terr.schism_event[0] == 'secede':
                        tclient.split(1)
                tclient.send_state(terr.op_unwrap, terr.conviction(), terr.fat_out(),
                                   terr.ht, terr.tilt, terr.omega_rad_s(),
                                   terr.facing(0.0))  # 正面方位(rad)。合わなければここを回す
                for _ti, _vel in terr_ticks:
                    tclient.tick(_ti, _vel, terr_pitch_class(terr.op_unwrap[_ti]))
                for _si, _dur, _amp in terr_says:
                    _conv = math.hypot(terr.vx[_si], terr.vy[_si])
                    tclient.say(_si, _dur, _amp, terr.op_unwrap[_si], _conv,
                                terr.w[_si], terr.ht[_si], terr.tilt[_si])
                mode_menu.territory_frame += 1
                if mode_menu.territory_frame % 4 == 0:
                    tclient.send_global(terr.R, terr.C, terr.camps, terr.mean_op())
                # キープアライブ: SCエンジンを途中で再起動してもフェードインが
                # 自己復旧するよう、シーンONを5秒ごとに再送(冪等)
                if mode_menu.territory_frame % 100 == 0:
                    tclient.scene(True)
            except Exception as e:
                print(f"[陣取りモード] OSC送信エラー: {e}")
                mode_menu.territory_client = None

        # ── モデル状態をロボットへマップ ──
        for k_ag, ag in enumerate(agents):
            # ヨー: モデルの向き(rad, 連続)→度
            ag.yaw = math.degrees(terr.th[k_ag]) % 360.0
            # ピッチ: tilt +1=下向き(聴衆へ) → VPythonでは負方向
            ag.pitch = max(-60.0, min(60.0, -60.0 * terr.tilt[k_ag]))
            # 高さ: ht 0=天井, 1=降下(確信が強いほど降りてくる)。最低到達点1.9m
            terr_tgt_z = maxZ - terr.ht[k_ag] * (maxZ - vz(1.9))
            # ウィンチが追える速さで頭打ちにする (指令だけ先へ進み実機が遅れるのを防ぐ)
            _zdes = ag.z + (terr_tgt_z - ag.z) * min(1.0, 3.0 * dt)
            _dzmax = winch_max_speed_mps * terr_z_speed_factor * dt
            ag.z += max(-_dzmax, min(_dzmax, _zdes - ag.z))
            ag.z = max(minZ, min(maxZ, ag.z))

            # 色: スペクトラム(彩度キープ)。遷移は色相環を歩かず、
            # RGB空間の最短距離を terr_color_smooth_s 秒の平滑で辿り、明度(最大成分)は正規化で維持。
            # 中間は2色の混合色(補色ペアなら一瞬白っぽく抜ける)になり、
            # レインボー掃引は起きない
            _aw = math.atan2(terr.vy[k_ag], terr.vx[k_ag])
            _hmap = _aw * (2.0 / 3.0) if _aw >= 0 else _aw * (4.0 / 3.0)
            _hue01 = (_hmap % (2 * math.pi)) / (2 * math.pi)
            _r0, _g0, _b0 = colorsys.hsv_to_rgb(_hue01, 1.0, 1.0)
            if ag.terr_disp_col is None:
                ag.terr_disp_col = vector(_r0, _g0, _b0)
            # 確信を失った筒は直前の色を保持(確信ゼロ付近の色相はノイズなので
            # 追従させない=溶解・離脱時のランダム色化を防ぐ)
            _conv_k = math.hypot(terr.vx[k_ag], terr.vy[k_ag])
            _k = min(1.0, dt / terr_color_smooth_s) * max(0.12, min(1.0, _conv_k / 0.35))
            _c = ag.terr_disp_col + (vector(_r0, _g0, _b0) - ag.terr_disp_col) * _k
            _m = max(_c.x, _c.y, _c.z)
            if _m > 1e-6:
                _c = _c / _m
            ag.terr_disp_col = _c
            # 硬直が進むほど後方が翳む(前線は明度1を保つ)
            _b = terr.brightness[k_ag]
            # 暗いほど白を混ぜて彩度を落とす(最大成分は1のままなので明度は不変)
            _cs = _c + (vector(1.0, 1.0, 1.0) - _c) * (terr_desat_dark * (1.0 - _b))
            # 明度は暗い側だけさらに絞る(前線 _b=1 では等倍のまま)
            _v = _b * (terr_dark_dim + (1.0 - terr_dark_dim) * _b)
            terr_color = _cs * _v
            ag.body.color = terr_color
            for _ld3, _ld2, _ in ag.leds:
                _ld3.color = _ld2.color = terr_color
            ag.current_color = terr_color
            ag.target_downlight = 0.0

            update_geometry(ag)
            ag.display()
            update_downlight_display(ag)
            send_queue.put(ag)

    elif mode_menu.selected == "縮む部屋" and PRESS_AVAILABLE:
        # ========================================================
        # 縮む部屋モード: パントマイム — 上下から見えない壁が迫り、
        # 筒がバウンスで壁を可視化 → 潰され微振動 → 壁消滅でエコーと共に離散。
        # モデルは press/press_model.py、音響は press_engine.scd (/press/*, 無くても動く)
        # ========================================================
        if not getattr(mode_menu, 'press_initialized', False):
            print("[縮む部屋] 初期化開始")
            mode_menu.press_initialized = True
            mode_menu.press_model = PressModel(
                [(ag.x - centerX, ag.y - centerY) for ag in agents],
                [ag.z for ag in agents],
                min_z=max(minZ, press_min_z), max_z=maxZ, crush_z=press_crush_z,
                winch_speed=winch_max_speed_mps, agent_length=agent_length)
            mode_menu.press_frame = 0
            mode_menu.press_active = True
            mode_menu.press_cols = [vector(*press_col_calm) for _ in agents]
            mode_menu.press_bri = [press_base_dim for _ in agents]   # 明るさ倍率 (平滑化後)
            try:
                mode_menu.press_client = PressClient()
                mode_menu.press_client.scene(True)
                mode_menu.press_client.reset()
            except Exception as e:
                print(f"[縮む部屋] 音響なしで続行: {e}")
                mode_menu.press_client = None
            # 見えない壁の3D表示 (シミュレータ専用、実機には存在しない)
            if not hasattr(mode_menu, 'press_wall_boxes'):
                mode_menu.press_wall_boxes = [
                    box(canvas=scene3d, pos=vector(centerX, centerY, maxZ),
                        size=vector(venue["room"][0] * 0.75, 0.02, venue["room"][1] * 0.6),
                        color=vector(0.65, 0.68, 0.78), opacity=0.14, visible=False)
                    for _ in range(2)]
            for ag in agents:
                ag.autonomous_mode = False
            print(f"[縮む部屋] {len(agents)}本で開始 (閉塞→圧搾→解放のサイクル)")

        pm = mode_menu.press_model
        pclient = mode_menu.press_client

        # ── モデルを1ステップ進める ──
        pm.step(dt)
        if pm.phase_event == 'squeeze':
            print(f"[縮む部屋] 圧搾: gap={pm.gap_c:.2f}m — 微振動{PRESS_SQUEEZE_S:.1f}s")
        elif pm.phase_event == 'release':
            print("[縮む部屋] 解放: 壁が消えた。エコーの中で離散")
        elif pm.phase_event == 'rest':
            print("[縮む部屋] 静止: 次のサイクルまで休息")
            # 1周完了 (拡散おわり) を Max の autoplay へ通知。
            # autoplay 中なら縮む部屋はここで終わり、次のシーン(魚群)へ直行する
            osc_client_max.send_message('/scene_done', 1)
            print("[縮む部屋] /scene_done → Max (autoplay なら次のシーンへ)")
        elif pm.phase_event == 'cycle':
            print("[縮む部屋] 新しい壁が迫り始める")

        # ── 音響へ送信 ──
        if pclient is not None:
            try:
                for _bi, _bvel, _bgap, _bwall, _bhz in pm.bounces:
                    pclient.bounce(_bi, _bvel, _bgap, _bwall, _bhz)
                if pm.phase_event == 'squeeze':
                    pclient.squeeze(PRESS_SQUEEZE_S, pm.gap_c)
                elif pm.phase_event == 'release':
                    pclient.release()
                elif pm.phase_event == 'cycle':
                    pclient.reset()
                mode_menu.press_frame += 1
                if mode_menu.press_frame % 4 == 0:
                    pclient.gap(pm.gap_c, pm.progress, pm.top.zc, pm.bot.zc)
                # キープアライブ: エンジン再起動後も5秒ごとのシーンONで自己復旧
                if mode_menu.press_frame % 100 == 0:
                    pclient.scene(True)
            except Exception as e:
                print(f"[縮む部屋] OSC送信エラー: {e}")
                mode_menu.press_client = None

        # ── 壁の3D表示を更新 ──
        _planes = pm.wall_planes()
        for _wk, _wbox in enumerate(mode_menu.press_wall_boxes):
            if _planes is None or not press_show_walls:
                _wbox.visible = False
            else:
                _zc, _sx, _sy = _planes[_wk]
                _n = vector(-_sx, -_sy, 1.0).norm()
                _a = cross(vector(0, 1, 0), _n).norm()
                _wbox.axis = _a * venue["room"][0] * 0.75
                _wbox.up = _n
                _wbox.size = vector(venue["room"][0] * 0.75, 0.02, venue["room"][1] * 0.6)
                _wbox.pos = vector(centerX, centerY, _zc)
                _wbox.visible = True

        # ── 筒へマップ ──
        # 地色: 個体の興奮で青(まだ打たれていない/落ち着いた)→赤(打たれて興奮)。
        # 解放=暖色、休息=暗く (フェーズの気分だけ全体共有)
        _calm = vector(*press_col_calm)
        _alarm = vector(*press_col_alarm)

        for k_ag, ag in enumerate(agents):
            ag.z = pm.z[k_ag]
            ag.yaw = pm.yaw[k_ag] % 360.0
            ag.pitch = max(-60.0, min(60.0, pm.pitch[k_ag]))
            if pm.phase == 'release':
                _tgt = vector(*press_base_warm)
            elif pm.phase == 'rest':
                _tgt = vector(*press_base_rest)
            else:
                _e = pm.excite[k_ag]
                _tgt = _calm * (1.0 - _e) + _alarm * _e
            # 白熱: 赤を超えて白へ。潰しで最大、解放でフェードアウト (モデル側で冷める)
            _h = pm.heat[k_ag]
            if _h > 0.001:
                _tgt = _tgt * (1.0 - _h) + vector(1, 1, 1) * _h
            _c = mode_menu.press_cols[k_ag]
            _c += (_tgt - _c) * min(1.0, dt / 0.8)
            mode_menu.press_cols[k_ag] = _c
            # バウンスの瞬間は白ではなく「その時の固有色」のまま明るく発光。
            # 増光は控えめ (×1.9): 最大の明るさ=白は潰しの白熱に取っておく
            _f = min(1.0, pm.flash[k_ag])
            _lvl = press_base_dim + (1.0 - press_base_dim) * max(_f, min(1.0, _h))
            _bt = _lvl * (1.0 + 0.9 * _f)
            # 明るさは段差なく: 上がるのは速く(0.12秒)、下がるのはゆっくり(0.6秒)追従
            _b = mode_menu.press_bri[k_ag]
            _b += (_bt - _b) * min(1.0, dt / (press_bri_attack_s if _bt > _b else press_bri_release_s))
            mode_menu.press_bri[k_ag] = _b
            press_color = vector(min(1.0, _c.x * _b),
                                 min(1.0, _c.y * _b),
                                 min(1.0, _c.z * _b))
            ag.body.color = press_color
            for _ld3, _ld2, _ in ag.leds:
                _ld3.color = _ld2.color = press_color
            ag.current_color = press_color
            ag.target_downlight = 0.0

            update_geometry(ag)
            ag.display()
            update_downlight_display(ag)
            send_queue.put(ag)

    elif mode_menu.selected == "待機モード":
        # 鑑賞者がいない間の待機: 定位置(天井)へゆっくり戻って静止し、
        # Perlinノイズの雲が 0〜idle_cloud_max の明るさでうっすら流れる (完全消灯にしない)
        for ag in agents:
            ag.autonomous_mode = False
            _dz = maxZ - ag.z
            _v = winch_max_speed_mps * dt
            ag.z += max(-_v, min(_v, _dz))
            ag.pitch += (0.0 - ag.pitch) * min(1.0, dt / 2.0)
            # 大きな雲が一方向へ流れ過ぎる: 座標を流れの分だけずらし、3軸目の時間で形もゆっくり変える。
            # 近くの筒は同じ雲に入るのでブロック状にそろって明滅する (2026-11-13。旧: 筒ごとにばらばら)
            _sa = math.radians(idle_cloud_dir_deg)
            _n = pnoise3((ag.x - idle_cloud_speed * math.cos(_sa) * sim_time) * idle_cloud_scale,
                         (ag.y - idle_cloud_speed * math.sin(_sa) * sim_time) * idle_cloud_scale,
                         sim_time * 0.03)
            # 低周波のノイズは振れ幅が小さいので強めに広げ、smoothstep で山と谷をなだらかに
            _t = max(0.0, min(1.0, _n * 1.3 + 0.5))
            _b = idle_cloud_min + (idle_cloud_max - idle_cloud_min) * _t * _t * (3.0 - 2.0 * _t)
            _c = vector(_b, _b, _b)   # 純白 (RGBがずれると色がチラつくので揃える 2026-11-13)
            ag.current_color = _c
            ag.body.color = _c
            for _ld3, _ld2, _ in ag.leds:
                _ld3.color = _ld2.color = _c
            ag.target_downlight = 0.0
            update_geometry(ag)
            ag.display()
            update_downlight_display(ag)
            send_queue.put(ag)

    elif mode_menu.selected == "マニュアルモード":
        # マニュアルモードの処理
        process_manual_commands()
        apply_manual_mode()

        # 表示更新・送信（全エージェントを毎フレーム送信）
        for ag in agents:
            ag.autonomous_mode = False  # ★マニュアルモードでは手動制御
            ag.display()
            update_downlight_display(ag)  # ← ダウンライト表示を更新
            send_queue.put(ag)  # ★コマンドの有無に関わらず全エージェントを送信


    # 音に対するインタラクティブモード
    apply_sound_reaction()     # ★追加★

    # 鑑賞者presence → Max autoplay へ (/presence 1/0。変化時+5秒ごとのキープアライブ)
    # UI.maxpat の「観客検出」トグルが OFF なら常に「いる」扱い (仕上げ中に待機へ落ちないように)
    _pnow = (sim_time - presence_last_seen) < presence_hold_s or params["presence_enable"] < 0.5
    if _pnow != presence_state or (sim_time - presence_last_sent) > 5.0:
        if _pnow != presence_state:
            print(f"[presence] {'検出' if _pnow else '不在'} → Max")
        presence_state = _pnow
        presence_last_sent = sim_time
        osc_client_max.send_message('/presence', 1 if _pnow else 0)

    # 3Dカメラ軌道更新
    camX = centerX + radius * math.cos(angle)
    camY = centerY + radius * math.sin(angle)
    scene3d.camera.pos  = vector(camX, camY, cameraHeight)
    scene3d.camera.axis = vector(centerX-camX,
                                 centerY-camY,
                                 press_crush_z-cameraHeight)   # 注視点も潰れ高さ = 水平目線

    # --- after -------------------------------------------------
    if sensor_mode and sensor_people:
        if sim_time - last_aud_msg_time > PRESENCE_TIMEOUT:
            for p in sensor_people:
                p.body.visible = p.head.visible = p.dot2d.visible = False
            # 2) 実体をリストから外す  ←★追加★
            sensor_people.clear()
            audiences.clear()          # audiences は検出ループで使われる

    # 各モード処理の後、メインループの最後に
    mode_menu.global_prev_mode = mode_menu.selected

    # モード変更時のフラグリセット（on_mode_select関数内に追加）
    if mode_menu.selected != "回る天井":
        mode_menu.ceiling_mode_initialized = False

    if mode_menu.selected != "魚群モード":
        mode_menu.fish_mode_initialized = False
        mode_menu.fish_reset_start = 0.0
        mode_menu.fish_reset_duration = 1.0

    if mode_menu.selected != "蜂シマーモード":
        # シマーモードの初期化フラグをリセット
        mode_menu.shimmer_initialized = False
    
    if mode_menu.selected != "天上天下モード":
        mode_menu.tenge_initialized = False
    
    if mode_menu.selected != "舞台挨拶モード":
        mode_menu.greeting_initialized = False
    
    if mode_menu.selected != "ホタルモード":
        mode_menu.firefly_initialized = False   

    if mode_menu.selected != "見えない蝶々モード":
        mode_menu.butterfly_initialized = False
        # 蝶を非表示にする
        if hasattr(mode_menu, 'butterfly') and mode_menu.butterfly:
            mode_menu.butterfly.set_visible(False)

    if mode_menu.selected != "The two of us":
        mode_menu.twofus_initialized = False

    if mode_menu.selected != "陣取りモード":
        if getattr(mode_menu, 'territory_active', False):
            try:
                if mode_menu.territory_client is not None:
                    mode_menu.territory_client.scene(False)
            except Exception:
                pass
            mode_menu.territory_active = False
        mode_menu.territory_initialized = False

    if mode_menu.selected != "縮む部屋":
        if getattr(mode_menu, 'press_active', False):
            try:
                if mode_menu.press_client is not None:
                    mode_menu.press_client.scene(False)
            except Exception:
                pass
            mode_menu.press_active = False
            for _wbox in getattr(mode_menu, 'press_wall_boxes', []):
                _wbox.visible = False
        mode_menu.press_initialized = False

    # ─── デッドノード表示更新 ──────────────────────────
    alive_set = get_alive_node_ids()
    has_any_heartbeat = len(alive_set) > 0
    for ag in agents:
        if has_any_heartbeat:
            is_dead = ag.node_id not in alive_set
        else:
            is_dead = False  # heartbeat未着＝テスト環境→全員生存扱い
        # 2D赤リング
        ag.dead_marker_2d.visible = is_dead
        # 3Dケーブル色（デッド→赤、生存→グレー）
        ag.cable.color = vector(1, 0.15, 0.15) if is_dead else color.gray(0.5)