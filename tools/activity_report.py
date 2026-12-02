#!/usr/bin/env python3
"""ComoNe 稼働日報: main.py が書く ~/fu_logs/activity_YYYY-MM-DD.csv を集計する。

使い方:
    python3 tools/activity_report.py                 # 今日、開館 10:00〜閉館 18:00
    python3 tools/activity_report.py 2026-12-02 --open 9 --close 17

ログは10秒に1行「時刻,モード,presence,人検出,生検出」(生検出は 2026-12-02 夜から)。
- 動作 = 待機モード以外（シーン再生中・切り替え中）
- 人検出 = GridEye が動いている人を見ていた時間（5分以上同じ場所の検出=静止物は除く。観客検出トグルとは無関係）
- 静止物 = 静止物だけが検出されていた時間（固定の熱源などの誤検出の目安）
- 記録なし = main.py が止まっていた等で行が無い時間
"""
import argparse, collections, datetime as dt, os, sys

STEP = 10  # 秒/行

ap = argparse.ArgumentParser()
ap.add_argument("date", nargs="?", default=dt.date.today().isoformat())
ap.add_argument("--open", type=int, default=10, help="開館時刻 [時]")
ap.add_argument("--close", type=int, default=18, help="閉館時刻 [時]")
ap.add_argument("--dir", default=os.path.expanduser("~/fu_logs"))
a = ap.parse_args()

path = os.path.join(a.dir, f"activity_{a.date}.csv")
if not os.path.exists(path):
    sys.exit(f"ログがありません: {path}")

run = collections.Counter(); seen = collections.Counter(); rows = collections.Counter()
still = collections.Counter()
scene = collections.Counter()
for line in open(path, encoding="utf-8"):
    p = line.rstrip("\n").split(",")
    if len(p) < 4:
        continue
    h = int(p[0][:2])
    if not (a.open <= h < a.close):
        continue
    rows[h] += 1
    if p[1] != "待機モード":
        run[h] += 1
        scene[p[1]] += 1
    if p[3] == "1":
        seen[h] += 1
    elif len(p) >= 5 and p[4] == "1":
        still[h] += 1

m = lambda n: n * STEP / 60
hours = a.close - a.open
print(f"FU ComoNe 稼働日報 {a.date}  開館 {a.open}:00〜閉館 {a.close}:00")
print(f"{'時間帯':<13}{'動作':>8}{'人検出':>9}{'静止物':>9}{'記録なし':>9}")
for h in range(a.open, a.close):
    nolog = max(0.0, 60 - m(rows[h]))
    bar = "█" * round(m(run[h]) / 5)
    print(f"{h:02d}:00-{h+1:02d}:00  {m(run[h]):5.0f}/60 {m(seen[h]):6.0f}分 {m(still[h]):6.0f}分 {nolog:7.0f}分  {bar}")
tr, ts, tl = m(sum(run.values())), m(sum(seen.values())), m(sum(rows.values()))
print(f"{'合計':<11}{tr:6.0f}/{hours*60}分 ({tr/(hours*60)*100:.0f}%)  人検出 {ts:.0f}分  静止物 {m(sum(still.values())):.0f}分  記録なし {hours*60-tl:.0f}分")
if scene:
    print("シーン別: " + "  ".join(f"{k} {m(v):.0f}分" for k, v in scene.most_common()))
