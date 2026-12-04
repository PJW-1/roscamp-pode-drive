# ---- 코스트맵 격자의 비용 조회와 장애물 검사(중심선 점, 켜면 실제 발자국도) ----
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

INSCRIBED = 99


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

    def cost_at(self, x: float, y: float) -> int | None:
        dx, dy = x - self.origin_x, y - self.origin_y
        c, s = math.cos(-self.origin_yaw), math.sin(-self.origin_yaw)
        gx, gy = c * dx - s * dy, s * dx + c * dy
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


# ---- 실제 발자국으로 막힘 판정(block_footprint, 기본 끔) ----
# 설계 docs/design_obstacle_footprint_2026-12-04.md.
# 켜면 위 중심선 판정 OR 발자국 판정이라 막힘은 늘기만 한다.
# local_costmap 다각형(base_footprint 틀). pode_nav_config nav2_params.yaml과 같아야 한다
# (시험으로 묶음)
LETHAL = 100
PODE_FOOTPRINT = ((0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056),
                  (-0.049, 0.049), (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037),
                  (-0.071, -0.042), (-0.049, -0.049), (-0.029, -0.056), (0.029, -0.056),
                  (0.036, -0.031), (0.040, -0.021))
TURN_STEP_RAD = 0.1  # 제자리 회전을 이 간격의 자세로 나눈다(뒤 모서리 0.0845 m에서 약 8 mm)
MAX_AGE_S = 2.0  # 이보다 오래된 격자로는 발자국 판정을 하지 않는다(obstacle_report와 같은 값)


def use_footprint(flag: bool, age_s: float) -> bool:
    return flag and age_s <= MAX_AGE_S


def poses_along(points: Sequence[Sequence[float]],
                yaw: float = 0.0) -> list[tuple[float, float, float]]:
    # 점마다 다음 다른 점을 향한 방향. 같은 점이 이어지거나 마지막 점이면 앞 방향,
    # 다른 점이 처음부터 없으면 yaw
    out = []
    for k, (x, y) in enumerate(points):
        for nx, ny in points[k + 1:]:
            if (nx, ny) != (x, y):
                yaw = math.atan2(ny - y, nx - x)
                break
        out.append((float(x), float(y), yaw))
    return out


def _turn(a: float, b: float, step: float) -> list[float]:
    # a에서 b까지 짧은 쪽으로 도는 중간 방향들(a는 빼고 b는 넣음)
    d = math.remainder(b - a, math.tau)
    n = max(1, math.ceil(abs(d) / step))
    return [a + d * k / n for k in range(1, n + 1)]


def footprint_poses(points: Sequence[Sequence[float]], pose: Sequence[float] | None = None,
                    end_yaw: float | None = None,
                    step: float = TURN_STEP_RAD) -> list[tuple[float, float, float]]:
    # 지금 자세, 지금 자리에서 경로 방향으로 도는 자세들, 경로 자세들,
    # 끝에서 목표 방향으로 도는 자세들
    if pose is None:
        path = poses_along(points)
        out = []
    else:
        x0, y0, yaw0 = float(pose[0]), float(pose[1]), float(pose[2])
        path = poses_along(points, yaw0)
        out = [(x0, y0, yaw0)]
        if path:
            out += [(x0, y0, a) for a in _turn(yaw0, path[0][2], step)]
    out += path
    if end_yaw is not None and path:
        x, y, a = path[-1]
        out += [(x, y, b) for b in _turn(a, float(end_yaw), step)]
    return out


def _inside(u: float, v: float, poly: Sequence[Sequence[float]]) -> bool:
    hit = False
    for (ax, ay), (bx, by) in zip(poly, [*poly[1:], poly[0]], strict=True):
        if (ay > v) != (by > v) and u < ax + (v - ay) * (bx - ax) / (by - ay):
            hit = not hit
    return hit


def _crosses(ax, ay, bx, by, x0, y0, x1, y1) -> bool:
    # 선분이 축 정렬 사각형을 지나는가(Liang-Barsky)
    t0, t1, dx, dy = 0.0, 1.0, bx - ax, by - ay
    for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
        if p == 0.0:
            if q < 0.0:
                return False
            continue
        t = q / p
        if p < 0.0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return False
    return True


def _seg_gap(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


def _box_gap(ax, ay, bx, by, x0, y0, x1, y1) -> float:
    # 선분과 사각형 사이 거리(지나면 0)
    if _crosses(ax, ay, bx, by, x0, y0, x1, y1):
        return 0.0
    ends = min(math.hypot(max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1))
               for px, py in ((ax, ay), (bx, by)))
    corners = min(_seg_gap(cx, cy, ax, ay, bx, by)
                  for cx, cy in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)))
    return min(ends, corners)


def footprint_hits(grid: Grid, poses: Sequence[Sequence[float]],
                   footprint: Sequence[Sequence[float]] = PODE_FOOTPRINT,
                   margin: float = 0.0) -> bool:
    # 치명 칸(사각형 전체)이 어느 자세의 발자국과 겹치거나 margin 안이면 참.
    # 99(내접) 이하와 미지 칸은 보지 않는다
    if not poses:
        return False
    poly = [(float(px), float(py)) for px, py in footprint]
    res = grid.resolution
    reach = max(math.hypot(px, py) for px, py in poly) + margin + res / math.sqrt(2.0)
    c, s = math.cos(-grid.origin_yaw), math.sin(-grid.origin_yaw)
    # 자세를 격자 틀로 옮기고 다각형 꼭짓점을 미리 놓는다
    placed = []
    for x, y, yaw in poses:
        gx = c * (x - grid.origin_x) - s * (y - grid.origin_y)
        gy = s * (x - grid.origin_x) + c * (y - grid.origin_y)
        ca, sa = math.cos(yaw - grid.origin_yaw), math.sin(yaw - grid.origin_yaw)
        placed.append((gx, gy, [(gx + ca * px - sa * py, gy + sa * px + ca * py)
                                for px, py in poly]))
    i0 = max(0, math.floor((min(p[0] for p in placed) - reach) / res))
    i1 = min(grid.width - 1, math.floor((max(p[0] for p in placed) + reach) / res))
    j0 = max(0, math.floor((min(p[1] for p in placed) - reach) / res))
    j1 = min(grid.height - 1, math.floor((max(p[1] for p in placed) + reach) / res))
    data, width = grid.data, grid.width
    for j in range(j0, j1 + 1):
        row = j * width
        y0, y1 = j * res, (j + 1) * res
        for i in range(i0, i1 + 1):
            if data[row + i] < LETHAL:
                continue
            x0, x1 = i * res, (i + 1) * res
            cx, cy = x0 + res / 2, y0 + res / 2
            for gx, gy, corners in placed:
                if (cx - gx) ** 2 + (cy - gy) ** 2 > reach * reach:
                    continue
                if _inside(cx, cy, corners):
                    return True
                for (ax, ay), (bx, by) in zip(corners, [*corners[1:], corners[0]], strict=True):
                    if _box_gap(ax, ay, bx, by, x0, y0, x1, y1) <= margin:
                        return True
    return False


def blocked_on(grid: Grid, points: Sequence[Sequence[float]], footprint: bool,
               margin: float = 0.0, pose: Sequence[float] | None = None,
               end_yaw: float | None = None) -> bool:
    # 끄면 지금 판정(중심선 점이 내접 칸 이상) 그대로. 켜면 지금 판정 OR 발자국 판정
    if obstacle_on(grid, points):
        return True
    if not footprint or not points:
        return False
    return footprint_hits(grid, footprint_poses(points, pose, end_yaw), margin=margin)
