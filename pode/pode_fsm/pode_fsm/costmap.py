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
# 자세 간격과 쓸림 여유. 판정이 덮는 움직임: 이어진 두 자세 사이를 곧게
# (위치는 직선, 방향은 짧은 쪽) 잇는다.
# (가) 곧은 이동(방향이 같고 그 방향으로만 감): 껍질의 앞뒤 길이가 옆 끝(반폭 0.056 m)에서도
#     0.058 m라 간격 PATH_STEP_M(0.04 m) 이하면 두 발자국의 합집합이 쓸린 영역을 덮는다. 여유 없음.
# (나) 그 밖(제자리 회전, 굽은 경로, 옆으로 옮김): 이동 t · 회전 r로 잘게 나눈다. 나눈 한 칸 안의
#     어느 몸 점도 가까운 쪽 끝 자세의 제자리에서 t/2 + 2 R sin(r/4) 안에 있다(R = 외접 반지름).
#     그 값을 두 끝 자세의 여유로 더해 쓸린 영역을 덮는다(제자리 회전 0.1 rad에서 4.2 mm).
TURN_STEP_RAD = 0.1
PATH_STEP_M = 0.04
FINE_STEP_M = 0.01  # (나)의 이동 간격
R_MAX = max(math.hypot(x, y) for x, y in PODE_FOOTPRINT)
BUCKET_M = 0.1  # 치명 칸을 찾을 때 묶는 크기(계산만 줄이고 판정은 바꾸지 않는다)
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


def _straight(a, b) -> bool:
    # 방향이 같고 그 방향 축으로만 옮기면 곧은 이동
    if abs(math.remainder(b[2] - a[2], math.tau)) > 1e-9:
        return False
    dx, dy = b[0] - a[0], b[1] - a[1]
    return abs(-dx * math.sin(a[2]) + dy * math.cos(a[2])) <= 1e-9


def _thinned(seq: list) -> list:
    # 곧은 이동이 이어지는 자세는 남긴 자세부터 따라간 길이가 PATH_STEP_M 안이면 가운데 것을 뺀다.
    # 따라간 길이가 남긴 자세와 다음 자세 사이 거리와 같을 때만(되돌아가는 점이 없을 때만) 뺀다.
    # 처음과 끝은 늘 남긴다
    if len(seq) <= 2:
        return list(seq)
    out, run = [seq[0]], 0.0
    for k in range(1, len(seq) - 1):
        a, b, c = out[-1], seq[k], seq[k + 1]
        run += math.dist(seq[k - 1][:2], b[:2])
        ahead = run + math.dist(b[:2], c[:2])
        if (_straight(a, b) and _straight(b, c) and ahead <= PATH_STEP_M
                and ahead <= math.dist(a[:2], c[:2]) + 1e-9):
            continue
        out.append(b)
        run = 0.0
    out.append(seq[-1])
    return out


def _filled(seq: list) -> list:
    # 자세 사이를 (가) PATH_STEP_M 이하 또는 (나) FINE_STEP_M · TURN_STEP_RAD 이하로 나누고
    # 여유를 붙인다.
    # 여유가 있는 자세는 (x, y, yaw, 여유), 없는 자세는 (x, y, yaw)
    out = [[float(seq[0][0]), float(seq[0][1]), float(seq[0][2]), 0.0]]
    for a, b in zip(seq, seq[1:], strict=False):
        dist = math.dist(a[:2], b[:2])
        d = math.remainder(b[2] - a[2], math.tau)
        if _straight(a, b):
            n, extra = max(1, math.ceil(dist / PATH_STEP_M)), 0.0
        else:
            n = max(1, math.ceil(dist / FINE_STEP_M), math.ceil(abs(d) / TURN_STEP_RAD))
            extra = dist / n / 2.0 + 2.0 * R_MAX * math.sin(abs(d) / n / 4.0)
        out[-1][3] = max(out[-1][3], extra)
        out += [[a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, a[2] + d * k / n,
                 extra] for k in range(1, n + 1)]
    return [tuple(p[:3]) if p[3] == 0.0 else tuple(p) for p in out]


def footprint_poses(points: Sequence[Sequence[float]], pose: Sequence[float] | None = None,
                    end_yaw: float | None = None) -> list[tuple[float, ...]]:
    # 지금 자세 → 제자리에서 경로 방향 → 경로 자세들 → 끝에서 목표 방향, 그 사이를 나눈 자세들
    if pose is None:
        path = poses_along(points)
        seq = list(path)
    else:
        x0, y0, yaw0 = float(pose[0]), float(pose[1]), float(pose[2])
        path = poses_along(points, yaw0)
        seq = [(x0, y0, yaw0)] + ([(x0, y0, path[0][2])] if path else []) + path
    if end_yaw is not None and path:
        seq.append((path[-1][0], path[-1][1], float(end_yaw)))
    if not seq:
        return []
    return _filled(_thinned(seq))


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
    # 껍질 변의 바깥 법선이다. margin은 각 축에서 껍질을 그만큼 밀어 본다(모서리는 조금 더 넓다).
    # 자세의 넷째 값(있으면)은 그 자세에만 더하는 쓸림 여유다(footprint_poses)
    hull = convex_hull(footprint)
    if len(hull) < 3:
        raise ValueError(f"footprint needs an area (3 or more points not on one line), "
                         f"got {list(footprint)!r}")
    if not poses:
        return False
    # 껍질 변마다 (로봇 틀의 바깥 법선, 원점에서 그 변까지 거리)
    normals = []
    for (ax, ay), (bx, by) in zip(hull, [*hull[1:], hull[0]], strict=True):
        length = math.hypot(bx - ax, by - ay)
        nx0, ny0 = (by - ay) / length, (ax - bx) / length
        normals.append((nx0, ny0, nx0 * ax + ny0 * ay))
    reach = max(math.hypot(px, py) for px, py in hull)
    umin, umax = min(p[0] for p in hull), max(p[0] for p in hull)
    vmin, vmax = min(p[1] for p in hull), max(p[1] for p in hull)
    res = grid.resolution
    half = res / 2.0
    diag = half * math.sqrt(2.0)
    c, s = math.cos(-grid.origin_yaw), math.sin(-grid.origin_yaw)
    # 자세를 격자 틀로 옮기고 외접원 + 여유를 덮는 사각형을 놓는다
    centred = []
    for p in poses:
        m = margin + (p[3] if len(p) > 3 else 0.0)
        gx = c * (p[0] - grid.origin_x) - s * (p[1] - grid.origin_y)
        gy = s * (p[0] - grid.origin_x) + c * (p[1] - grid.origin_y)
        centred.append((gx, gy, p[2] - grid.origin_yaw, m, reach + m))
    # 그 사각형들 안의 치명 칸만 모은다. 경계에 맞닿은 칸도 겹침으로 보므로(x1 < bx0),
    # 최소 쪽은 그 경계에서 끝나는 칸부터 본다
    i0 = max(0, math.ceil(min(q[0] - q[4] for q in centred) / res) - 1)
    i1 = min(grid.width - 1, math.floor(max(q[0] + q[4] for q in centred) / res))
    j0 = max(0, math.ceil(min(q[1] - q[4] for q in centred) / res) - 1)
    j1 = min(grid.height - 1, math.floor(max(q[1] + q[4] for q in centred) / res))
    data, width = grid.data, grid.width
    lethal = [(i * res, j * res, (i + 1) * res, (j + 1) * res, (i + 0.5) * res, (j + 0.5) * res)
              for j in range(j0, j1 + 1) for i in range(i0, i1 + 1)
              if data[j * width + i] >= LETHAL]
    if not lethal:
        return False
    # 치명 칸을 BUCKET_M 칸으로 묶어 자세마다 둘레의 묶음만 본다
    buckets: dict = {}
    for b in lethal:
        buckets.setdefault((math.floor(b[0] / BUCKET_M), math.floor(b[1] / BUCKET_M)),
                           []).append(b)
    # 가까운 치명 칸이 있는 자세만 껍질을 놓고 분리축으로 본다
    for gx, gy, yaw, m, r in centred:
        ca, sa = math.cos(yaw), math.sin(yaw)
        # 로봇 틀 둘레 사각형(칸 반 대각선 + 여유만큼 넓힘) 밖 칸은 껍질을 놓기 전에 거른다
        lo_u, hi_u, lo_v, hi_v = umin - m - diag, umax + m + diag, vmin - m - diag, vmax + m + diag
        near = [b for ki in range(math.floor((gx - r - res) / BUCKET_M),
                                  math.floor((gx + r) / BUCKET_M) + 1)
                for kj in range(math.floor((gy - r - res) / BUCKET_M),
                                math.floor((gy + r) / BUCKET_M) + 1)
                for b in buckets.get((ki, kj), ())
                if lo_u <= ca * (b[4] - gx) + sa * (b[5] - gy) <= hi_u
                and lo_v <= ca * (b[5] - gy) - sa * (b[4] - gx) <= hi_v]
        if not near:
            continue
        xs = [gx + ca * px - sa * py for px, py in hull]
        ys = [gy + sa * px + ca * py for px, py in hull]
        bx0, by0, bx1, by1 = min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m
        planes = []
        for nx0, ny0, d0 in normals:
            nx, ny = ca * nx0 - sa * ny0, sa * nx0 + ca * ny0
            planes.append((nx, ny, nx * gx + ny * gy + d0 + half * (abs(nx) + abs(ny)) + m))
        for x0, y0, x1, y1, cx, cy in near:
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
