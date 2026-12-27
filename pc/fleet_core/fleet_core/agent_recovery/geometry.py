# ---- 에이전트 상태에 넣는 자리 계산(관제가 아는 것): 지도의 진열대 · 경기장 테두리, 금지 구역, 다른 로봇 · 사람의 몸 ----
# 지도에 없는 물체(상자)는 로봇의 local costmap으로 본다(local_map.py). view.py가 둘을 함께 쓴다. 순수 함수다
from __future__ import annotations

import math

from fleet_core.fleet_map.keepout import in_keepout

RAY_MAX_M = 1.0  # 여유는 이 거리까지만 잰다(넘으면 이 값)
RAY_STEP_M = 0.01
MARGIN_M = 0.02  # 빈 점 판정에서 몸에 더하는 여유
DIRS = ("front", "front-left", "left", "back-left", "back", "back-right", "right", "front-right")


def _rect_gap(p, rect) -> float:
    x0, y0, x1, y1 = rect
    dx = max(x0 - p[0], 0.0, p[0] - x1)
    dy = max(y0 - p[1], 0.0, p[1] - y1)
    return math.hypot(dx, dy)


class Scene:
    """한 판단 동안 쓰는 둘레 모습. discs는 다른 로봇 · 사람 (x, y, 몸 반지름)."""

    def __init__(self, site, body_m: float, discs=()):
        self.site, self.body_m, self.discs = site, body_m, tuple(discs)
        x0, y0, x1, y1 = site.bounds()
        self.bounds = (x0, y0, x1, y1)

    # ---- 점 하나가 막혔나(점 크기 0) ----
    def hit(self, p) -> bool:
        x0, y0, x1, y1 = self.bounds
        if not (x0 <= p[0] <= x1 and y0 <= p[1] <= y1):
            return True
        if any(_rect_gap(p, shelf) <= 0.0 for shelf in self.site.shelves):
            return True
        return any(math.dist(p, (x, y)) <= r for x, y, r in self.discs)

    # ---- 몸(반지름 body + margin)이 p에 설 수 있나 ----
    def fits(self, p, margin: float = MARGIN_M) -> bool:
        reach = self.body_m + margin
        x0, y0, x1, y1 = self.bounds
        if not (x0 + reach <= p[0] <= x1 - reach and y0 + reach <= p[1] <= y1 - reach):
            return False
        if any(_rect_gap(p, shelf) < reach for shelf in self.site.shelves):
            return False
        return not any(math.dist(p, (x, y)) < reach + r for x, y, r in self.discs)

    # ---- 몸 가장자리에서 가장 가까운 막힌 것까지(look까지만 잰다. 겹치면 음수) ----
    def gap(self, p, look: float = 0.3) -> float:
        return min(self._fixed_gap(p, look), self._disc_gap(p, look))

    def _fixed_gap(self, p, look: float = 0.3) -> float:
        """진열대 · 경기장 벽까지."""
        x0, y0, x1, y1 = self.bounds
        d = min([p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1], *(_rect_gap(p, shelf) for shelf in self.site.shelves)])
        return min(d - self.body_m, look)

    def _disc_gap(self, p, look: float = 0.3) -> float:
        """다른 로봇 · 사람까지."""
        return min((math.dist(p, (x, y)) - r - self.body_m for x, y, r in self.discs), default=look)

    # ---- a에서 b까지 곧게 갈 때 몸 전체가 지나는 자리 ----
    def sweep_ok(self, a, b, margin: float = MARGIN_M, step: float = 0.01, tol: float = 0.005,
                 nearer: float = 0.0) -> bool:
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        return self.path_ok([(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)],
                            margin, tol, nearer)

    # ---- 휘는 길까지: 점들을 차례로 지날 때 ----
    def path_ok(self, points, margin: float = MARGIN_M, tol: float = 0.005, nearer: float = 0.0) -> bool:
        """지나는 자리마다 몸 둘레 여유가 margin 이상이어야 한다. 이미 그보다 가까이 선 채 시작하면
        시작 여유보다 tol 넘게 가까워지지만 않으면 된다(진열대와 나란히 물러나기). 겹침(음수)은 허용하지 않고,
        이미 겹친 채 시작하면 더 깊어지지 않아야 한다. 진열대 · 벽과 다른 로봇 · 사람은 따로 견준다.
        nearer: 진열대 · 벽에는 이만큼 더 깊어져도 된다. 몸을 원으로 보면 진열대에 나란히 붙어 선 로봇은 4 cm쯤 겹쳐 보여,
        0.2도만 기울어도 나란한 후진이 거절된다(12-24 점검). 몸 다각형으로도 재는 쪽(known_map.comes_closer)만 준다."""
        for gap, deeper in ((self._fixed_gap, nearer), (self._disc_gap, 0.0)):
            start = gap(points[0])
            need = max(min(start, margin) - tol, min(start, 0.0) - deeper)
            if any(gap(q) < need for q in points[1:]):
                return False
        return True

    # ---- 자세에서 한 방향으로 몸 가장자리부터 처음 막힌 곳까지 ----
    def ray(self, x: float, y: float, angle: float) -> float:
        ux, uy = math.cos(angle), math.sin(angle)
        s = self.body_m
        while s <= self.body_m + RAY_MAX_M:
            if self.hit((x + ux * s, y + uy * s)):
                return round(max(0.0, s - self.body_m), 3)
            s += RAY_STEP_M
        return RAY_MAX_M


def clearance(scene: Scene, pose) -> dict:
    x, y, yaw = pose
    return {name: scene.ray(x, y, yaw + turn) for name, turn in
            (("front", 0.0), ("left", math.pi / 2), ("back", math.pi), ("right", -math.pi / 2))}


def free_points(pose, can_go, reaches=(0.25, 0.45), keep=4) -> list:
    """둘레 여덟 방향에서 곧게 갈 수 있는 점. can_go(x, y)는 이동 도구의 검사 그대로다(낸 점은 도구가 받는다)."""
    x, y, yaw = pose
    out = []
    for reach in reaches:
        for k, name in enumerate(DIRS):
            a = yaw + k * math.pi / 4
            p = (round(x + reach * math.cos(a), 3), round(y + reach * math.sin(a), 3))
            if can_go(*p):
                out.append({"x": p[0], "y": p[1], "dir": name, "dist_m": reach})
    return out[:keep] if keep else out


def keepout_exit(site, pose, can_go, reach_m: float = 0.8, step_m: float = 0.05) -> dict | None:
    """금지 구역 밖에서, 지금 자리에서 곧게 갈 수 있는 가장 가까운 점(16 방향 · step_m 고리)."""
    x, y, _ = pose
    r = step_m
    while r <= reach_m + 1e-9:
        for k in range(16):
            a = k * math.pi / 8
            p = (round(x + r * math.cos(a), 3), round(y + r * math.sin(a), 3))
            if not in_keepout(site, *p) and can_go(*p):
                return {"x": p[0], "y": p[1], "dist_m": round(r, 3)}
        r += step_m
    return None
