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
# 제자리 회전 자세 간격. 뒤 모서리(0.0845 m)가 한 간격에 17 mm 움직이고 두 자세 사이 빈 틈의 깊이는
# 1 mm 안이라 2.5 cm 칸 사각형이 그 틈에만 들어갈 수 없다
TURN_STEP_RAD = 0.2
# 경로 자세 간격. 몸의 앞뒤 길이가 옆 끝(반폭 0.056 m)에서도 0.058 m라
# 0.04 m 간격이면 자세 사이가 이어진다
PATH_STEP_M = 0.04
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


def _thinned(poses: list, step_m: float) -> list:
    # 앞 자세에서 step_m 넘게 떨어질 자세 바로 앞 자세만 남긴다(간격 ≤ step_m).
    # 처음과 끝은 늘 남긴다
    if len(poses) <= 2:
        return list(poses)
    out = [poses[0]]
    for k in range(1, len(poses) - 1):
        if math.dist(out[-1][:2], poses[k + 1][:2]) > step_m:
            out.append(poses[k])
    out.append(poses[-1])
    return out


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
    out += _thinned(path, PATH_STEP_M)
    if end_yaw is not None and path:
        x, y, a = path[-1]
        out += [(x, y, b) for b in _turn(a, float(end_yaw), step)]
    return out


def convex_hull(points: Sequence[Sequence[float]]) -> list[tuple[float, float]]:
    # 반시계 방향 볼록 껍질(monotone chain).
    # 발자국 다각형의 오목한 꼭짓점 넷(변에서 2 mm 안)을 메워 조금 넓게 본다
    pts = sorted({(float(x), float(y)) for x, y in points})
    if len(pts) <= 2:
        return pts

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0.0:
                out.pop()
            out.append(p)
        return out[:-1]
    return half(pts) + half(pts[::-1])


def footprint_hits(grid: Grid, poses: Sequence[Sequence[float]],
                   footprint: Sequence[Sequence[float]] = PODE_FOOTPRINT,
                   margin: float = 0.0) -> bool:
    # 치명 칸(사각형 전체)이 어느 자세의 발자국(볼록 껍질)과 겹치거나 margin 안이면 참.
    # 99(내접) 이하와 미지 칸은 보지 않는다. 겹침은 분리축으로 본다: 축은 칸의 x · y(둘레 사각형)와
    # 껍질 변의 바깥 법선이다. margin은 각 축에서 껍질을 그만큼 밀어 본다(모서리는 조금 더 넓다)
    if not poses:
        return False
    hull = convex_hull(footprint)
    normals = []
    for (ax, ay), (bx, by) in zip(hull, [*hull[1:], hull[0]], strict=True):
        length = math.hypot(bx - ax, by - ay)
        normals.append(((by - ay) / length, (ax - bx) / length, ax, ay))
    res = grid.resolution
    half = res / 2.0
    c, s = math.cos(-grid.origin_yaw), math.sin(-grid.origin_yaw)
    # 자세를 격자 틀로 옮겨 (margin만큼 넓힌) 둘레 사각형과
    # 변마다 (법선, 칸 중심의 한계)를 미리 놓는다
    placed = []
    for x, y, yaw in poses:
        gx = c * (x - grid.origin_x) - s * (y - grid.origin_y)
        gy = s * (x - grid.origin_x) + c * (y - grid.origin_y)
        ca, sa = math.cos(yaw - grid.origin_yaw), math.sin(yaw - grid.origin_yaw)
        xs = [gx + ca * px - sa * py for px, py in hull]
        ys = [gy + sa * px + ca * py for px, py in hull]
        planes = []
        for nx0, ny0, ax, ay in normals:
            nx, ny = ca * nx0 - sa * ny0, sa * nx0 + ca * ny0
            wx, wy = gx + ca * ax - sa * ay, gy + sa * ax + ca * ay
            planes.append((nx, ny, nx * wx + ny * wy + half * (abs(nx) + abs(ny)) + margin))
        placed.append((min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin,
                       planes))
    i0 = max(0, math.floor(min(p[0] for p in placed) / res))
    i1 = min(grid.width - 1, math.floor(max(p[2] for p in placed) / res))
    j0 = max(0, math.floor(min(p[1] for p in placed) / res))
    j1 = min(grid.height - 1, math.floor(max(p[3] for p in placed) / res))
    data, width = grid.data, grid.width
    for j in range(j0, j1 + 1):
        row = j * width
        y0, y1 = j * res, (j + 1) * res
        cy = y0 + half
        for i in range(i0, i1 + 1):
            if data[row + i] < LETHAL:
                continue
            x0, x1 = i * res, (i + 1) * res
            cx = x0 + half
            for bx0, by0, bx1, by1, planes in placed:
                if x1 < bx0 or x0 > bx1 or y1 < by0 or y0 > by1:
                    continue
                for nx, ny, limit in planes:
                    if nx * cx + ny * cy > limit:
                        break
                else:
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
