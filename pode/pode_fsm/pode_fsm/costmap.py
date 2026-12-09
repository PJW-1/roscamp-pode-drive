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

    def world(self, gx: float, gy: float) -> tuple[float, float]:
        """local의 역: 격자 안 좌표를 격자 프레임 좌표로."""
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        return self.origin_x + c * gx - s * gy, self.origin_y + s * gx + c * gy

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


def from_frame(points: Sequence[Sequence[float]],
               tf: tuple[float, float, float]) -> list[tuple[float, float]]:
    """to_frame의 역."""
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * (px - tx) + s * (py - ty), -s * (px - tx) + c * (py - ty)) for px, py in points]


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
              threshold: int = LETHAL,
              centres: Sequence[Sequence[float]] | None = None) -> tuple[int, tuple[float, float]] | None:
    """중심이 margin만큼 넓힌 다각형 안에 드는 비용 threshold 이상 칸이 있는 첫 다각형 번호와,
    그 다각형의 기준점(centres[k], 없으면 꼭짓점 평균)에 가장 가까운 그런 칸의 중심(입력 프레임). 없으면 None."""
    r = grid.resolution
    for k, shape in enumerate(shapes):
        poly = [grid.local(x, y) for x, y in shape]
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        mx, my = grid.local(*centres[k][:2]) if centres else (sum(xs) / len(xs), sum(ys) / len(ys))
        best = None
        i0, i1 = max(0, math.floor((min(xs) - margin) / r)), min(grid.width - 1, math.floor((max(xs) + margin) / r))
        j0, j1 = max(0, math.floor((min(ys) - margin) / r)), min(grid.height - 1, math.floor((max(ys) + margin) / r))
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if grid.data[j * grid.width + i] < threshold:
                    continue
                cx, cy = (i + 0.5) * r, (j + 0.5) * r
                if _inside(cx, cy, poly) or _edge_dist(cx, cy, poly) <= margin:
                    d = (cx - mx) ** 2 + (cy - my) ** 2
                    if best is None or d < best[0]:
                        best = (d, cx, cy)
        if best is not None:
            return k, grid.world(best[1], best[2])
    return None


def lethal_in_frame(grid: Grid, shapes, margin: float, centres,
                    tf: tuple[float, float, float] | None) -> tuple[int, tuple[float, float]] | None:
    """지도 프레임 다각형 · 기준점을 tf(지도 -> costmap 프레임, None이면 같은 프레임)로 옮겨 lethal_in을 보고,
    걸린 칸 중심은 지도 프레임으로 되돌린다."""
    if tf is not None:
        shapes = [to_frame(shape, tf) for shape in shapes]
        centres = to_frame(centres, tf) if centres else None
    hit = lethal_in(grid, shapes, margin, centres=centres)
    if hit is None or tf is None:
        return hit
    return hit[0], from_frame([hit[1]], tf)[0]


# ---- 점 질의(호출)와 몸 모양 질의(lethal_in)를 함께 내는 콜러블 ----
class CostmapQuery:
    def __init__(self, points: Callable[[Sequence[Sequence[float]]], bool],
                 shapes: Callable[..., tuple[int, tuple[float, float]] | None],
                 sweep: Callable[..., object] | None = None):
        self._points = points
        self.lethal_in = shapes
        if sweep is not None:  # 회전 안전: sweep.query와 같은 인자, 지도 프레임. None 빔, 점 걸림, False 모름
            self.sweep = sweep

    def __call__(self, points) -> bool:
        return self._points(points)
