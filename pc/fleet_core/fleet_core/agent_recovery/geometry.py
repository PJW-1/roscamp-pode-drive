# ---- 에이전트 상태에 넣는 자리 계산: 앞뒤좌우 여유, 빈 점, 금지 구역 밖 가장 가까운 점 ----
# 관제가 아는 것만 쓴다: 지도의 진열대 · 경기장 테두리, 금지 구역, 다른 로봇 몸, (받았으면) 로봇의 전역 costmap 치명 칸.
# 순수 함수다. 모르는 것(costmap이 없을 때의 상자)은 보이지 않으니, 여유는 "아는 것까지의 거리"다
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


def _cell(lmap, centre) -> tuple:
    h = lmap.res / 2
    return (centre[0] - h, centre[1] - h, centre[0] + h, centre[1] + h)


class Scene:
    """한 판단 동안 쓰는 둘레 모습. discs는 다른 로봇 (x, y, 몸 반지름), lmap은 LethalMap 또는 None."""

    def __init__(self, site, body_m: float, discs=(), lmap=None):
        self.site, self.body_m, self.discs, self.lmap = site, body_m, tuple(discs), lmap
        x0, y0, x1, y1 = site.bounds()
        self.bounds = (x0, y0, x1, y1)

    # ---- 점 하나가 막혔나(점 크기 0) ----
    def hit(self, p) -> bool:
        x0, y0, x1, y1 = self.bounds
        if not (x0 <= p[0] <= x1 and y0 <= p[1] <= y1):
            return True
        if any(_rect_gap(p, shelf) <= 0.0 for shelf in self.site.shelves):
            return True
        if any(math.dist(p, (x, y)) <= r for x, y, r in self.discs):
            return True
        return self.lmap is not None and self.lmap.inside(p) and bool(self.lmap.near(p, 0.0))

    # ---- 몸(반지름 body + margin)이 p에 설 수 있나 ----
    def fits(self, p, margin: float = MARGIN_M) -> bool:
        reach = self.body_m + margin
        x0, y0, x1, y1 = self.bounds
        if not (x0 + reach <= p[0] <= x1 - reach and y0 + reach <= p[1] <= y1 - reach):
            return False
        if any(_rect_gap(p, shelf) < reach for shelf in self.site.shelves):
            return False
        if any(math.dist(p, (x, y)) < reach + r for x, y, r in self.discs):
            return False
        return not (self.lmap is not None and any(_rect_gap(p, _cell(self.lmap, c)) < reach
                                                    for c in self.lmap.near(p, reach)))

    # ---- 몸 가장자리에서 가장 가까운 막힌 것까지(look까지만 잰다. 겹치면 음수) ----
    def gap(self, p, look: float = 0.3) -> float:
        x0, y0, x1, y1 = self.bounds
        d = min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1])
        for shelf in self.site.shelves:
            d = min(d, _rect_gap(p, shelf))
        for x, y, r in self.discs:
            d = min(d, math.dist(p, (x, y)) - r)
        if self.lmap is not None:  # 칸은 네모다. 중심이 지도 밖이어도 지도 안 칸을 본다
            for c in self.lmap.near(p, self.body_m + look):
                d = min(d, _rect_gap(p, _cell(self.lmap, c)))
        return min(d - self.body_m, look)

    # ---- a에서 b까지 곧게 갈 때 몸 전체가 지나는 자리 ----
    def sweep_ok(self, a, b, margin: float = MARGIN_M, step: float = 0.01, tol: float = 0.005) -> bool:
        """지나는 자리마다 몸 둘레 여유가 margin 이상이어야 한다. 이미 그보다 가까이 선 채 시작하면
        시작 여유보다 tol 넘게 가까워지지만 않으면 된다(진열대와 나란히 물러나기). 겹침(음수)은 허용하지 않고,
        이미 겹친 채 시작하면 더 깊어지지 않아야 한다."""
        start = self.gap(a)
        need = max(min(start, margin) - tol, min(start, 0.0))
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        for k in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if self.gap(q) < need:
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


def free_points(scene: Scene, pose, reaches=(0.25, 0.45), keep=4) -> list:
    """몸이 설 수 있고 금지 구역 밖이며, 지금 자리에서 곧게 갈 때 막힌 것을 지나지 않는 점."""
    x, y, yaw = pose
    out = []
    for reach in reaches:
        for k, name in enumerate(DIRS):
            a = yaw + k * math.pi / 4
            p = (round(x + reach * math.cos(a), 3), round(y + reach * math.sin(a), 3))
            if not scene.fits(p) or in_keepout(scene.site, *p):
                continue
            if scene.ray(x, y, a) + scene.body_m < reach or not scene.sweep_ok((x, y), p):
                continue  # 가는 길에 막힌 것이 있다(가운데 줄 또는 몸이 지나는 자리)
            out.append({"x": p[0], "y": p[1], "dir": name, "dist_m": reach})
    return out[:keep] if keep else out


def keepout_exit(scene: Scene, pose, reach_m: float = 0.8, step_m: float = 0.05) -> dict | None:
    """금지 구역 밖에서 몸이 설 수 있는 가장 가까운 점(16 방향 · step_m 고리)."""
    x, y, _ = pose
    r = step_m
    while r <= reach_m + 1e-9:
        for k in range(16):
            a = k * math.pi / 8
            p = (round(x + r * math.cos(a), 3), round(y + r * math.sin(a), 3))
            if not in_keepout(scene.site, *p) and scene.fits(p):
                return {"x": p[0], "y": p[1], "dist_m": round(r, 3)}
        r += step_m
    return None
