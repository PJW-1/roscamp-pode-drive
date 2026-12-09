# ---- 코스트맵 격자의 비용 조회와 장애물 검사 ----
from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass

INSCRIBED = 99
LETHAL = 100


# ---- 코스트맵 격자와 좌표별 비용 조회 ----
@dataclass(frozen=True)
class Grid:
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    width: int
    height: int
    data: Sequence[int]

    def local(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = math.cos(-self.origin_yaw), math.sin(-self.origin_yaw)
        return c * dx - s * dy, s * dx + c * dy

    def cost_at(self, x: float, y: float) -> int | None:
        gx, gy = self.local(x, y)
        i, j = math.floor(gx / self.resolution), math.floor(gy / self.resolution)
        if not (0 <= i < self.width and 0 <= j < self.height):
            return None
        return int(self.data[j * self.width + i])


# ---- 점 좌표 변환과 장애물 위 점 검사 ----
def to_frame(points: Sequence[Sequence[float]],
             tf: tuple[float, float, float]) -> list[tuple[float, float]]:
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return [(tx + c * px - s * py, ty + s * px + c * py) for px, py in points]


def obstacle_on(grid: Grid, points: Sequence[Sequence[float]],
                threshold: int = INSCRIBED) -> bool:
    for x, y in points:
        cost = grid.cost_at(x, y)
        if cost is not None and cost >= threshold:
            return True
    return False


# ---- 다각형(넓힘 포함) 안에 중심이 드는 LETHAL 칸 검사 ----
def _inside(x: float, y: float, poly: Sequence[tuple[float, float]]) -> bool:
    hit = False
    for (ax, ay), (bx, by) in zip(poly, [*poly[1:], poly[0]]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            hit = not hit
    return hit


def _edge_dist(x: float, y: float, poly: Sequence[tuple[float, float]]) -> float:
    best = math.inf
    for (ax, ay), (bx, by) in zip(poly, [*poly[1:], poly[0]]):
        vx, vy = bx - ax, by - ay
        seg = vx * vx + vy * vy
        f = 0.0 if seg == 0.0 else min(max(((x - ax) * vx + (y - ay) * vy) / seg, 0.0), 1.0)
        best = min(best, math.hypot(x - ax - f * vx, y - ay - f * vy))
    return best


def lethal_in(grid: Grid, shapes: Sequence[Sequence[Sequence[float]]], margin: float,
              threshold: int = LETHAL) -> int | None:
    """중심이 margin만큼 넓힌 다각형 안에 드는 비용 threshold 이상 칸이 있는 첫 다각형 번호."""
    r = grid.resolution
    for k, shape in enumerate(shapes):
        poly = [grid.local(x, y) for x, y in shape]
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        i0, i1 = max(0, math.floor((min(xs) - margin) / r)), min(grid.width - 1, math.floor((max(xs) + margin) / r))
        j0, j1 = max(0, math.floor((min(ys) - margin) / r)), min(grid.height - 1, math.floor((max(ys) + margin) / r))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if grid.data[j * grid.width + i] < threshold:
                    continue
                cx, cy = (i + 0.5) * r, (j + 0.5) * r
                if _inside(cx, cy, poly) or _edge_dist(cx, cy, poly) <= margin:
                    return k
    return None


# ---- 점 질의(호출)와 몸 모양 질의(lethal_in)를 함께 내는 콜러블 ----
class CostmapQuery:
    def __init__(self, points: Callable[[Sequence[Sequence[float]]], bool],
                 shapes: Callable[[Sequence[Sequence[Sequence[float]]], float], int | None]):
        self._points = points
        self.lethal_in = shapes

    def __call__(self, points) -> bool:
        return self._points(points)
