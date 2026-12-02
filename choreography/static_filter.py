"""GridEye の「動かない検出」を背景として無視するフィルタ (2026-12-02 ComoNe)。

ComoNe では x=+1.77, y=-3.06 m 付近に一日中検出が出続け (固定の熱源と推定)、
presence が常に 1 になって待機モードに入らなかった。

検出点ごとに「錨 (anchor)」を作り、同じ錨の半径内に居続けた時間を数える。
still_s 秒以上同じ場所に居続けた検出は静止物として presence に数えない。
forget_s 秒その錨に検出が来なければ錨を消す (人が去った/熱源が消えた)。
"""
import math


class StaticFilter:
    def __init__(self, radius=0.4, still_s=300.0, forget_s=30.0, max_anchors=64):
        self.radius = radius        # 同じ場所とみなす半径 [m]
        self.still_s = still_s      # これ以上居続けたら静止物 [s]
        self.forget_s = forget_s    # これだけ来なければ錨を消す [s]
        self.max_anchors = max_anchors
        self.anchors = []           # dict(x, y, first, last)

    def update(self, coords, now):
        """coords: [(x, y), ...] [m]。戻り値 (動いている検出の数, 静止物の数)"""
        self.anchors = [a for a in self.anchors if now - a["last"] <= self.forget_s]
        moving = static = 0
        for x, y in coords:
            best, bd = None, self.radius
            for a in self.anchors:
                d = math.hypot(x - a["x"], y - a["y"])
                if d <= bd:
                    best, bd = a, d
            if best is None:
                if len(self.anchors) >= self.max_anchors:
                    self.anchors.sort(key=lambda a: a["last"])
                    self.anchors.pop(0)
                best = {"x": x, "y": y, "first": now, "last": now}
                self.anchors.append(best)
            best["last"] = now
            if now - best["first"] >= self.still_s:
                static += 1
            else:
                moving += 1
        return moving, static

    def static_points(self, now):
        return [(a["x"], a["y"]) for a in self.anchors if now - a["first"] >= self.still_s]
