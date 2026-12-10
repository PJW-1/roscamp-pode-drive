"""다음 판 안(계획서 8절) 숫자: 가장자리 다리의 벽-벽 안쪽 모서리를 반지름 r로 둥글게 보냈을 때의 덮는 범위와 고른 자리 틈.
  cd pc/fleet_core && PYTHONPATH=$PWD python3 ../../results/2026-12-10/fw_gap4/scripts/corner_round.py
계획은 coverage.make_plan(edge_gap_m=0.04) 그대로, 덮음은 coverage_gap.py와 같은 5 mm 평가 격자로 센다.
"""
import math
from itertools import pairwise

import numpy as np
from fleet_core import coverage as C
from fleet_core.fleet_map import load_fleet_map

RES = 0.005
GAP = 0.04
PICK_DEG = 15.0
site = load_fleet_map("v7")
x0, y0, x1, y1 = site.bounds()
xs = x0 + (np.arange(math.ceil((x1 - x0) / RES)) + 0.5) * RES
ys = y0 + (np.arange(math.ceil((y1 - y0) / RES)) + 0.5) * RES
X, Y = np.meshgrid(xs, ys)
floor = np.zeros_like(X, dtype=bool)
for r in site.zones[C.FLOOR_ZONE].rects:
    floor |= C._inside(r, X, Y)
for r in dict.fromkeys((*site.shelves, *site.sim_shelves)):
    floor &= ~C._inside(r, X, Y)


def hit(paths, half=C.CLEAN_WIDTH_M / 2):
    """coverage_gap.py의 hit와 같은 셈(경로를 TURN_RADIUS_M으로 둥글게 바꾼 뒤 청소 폭)."""
    h = np.zeros(X.shape, dtype=bool)
    for path in paths:
        pts = C.rounded(path, C.TURN_RADIUS_M)
        if len(pts) == 1:
            pts = [pts[0], pts[0]]
        for a, b in pairwise(pts):
            i0, i1 = np.searchsorted(xs, min(a[0], b[0]) - half), np.searchsorted(xs, max(a[0], b[0]) + half)
            j0, j1 = np.searchsorted(ys, min(a[1], b[1]) - half), np.searchsorted(ys, max(a[1], b[1]) + half)
            sx, sy = X[j0:j1, i0:i1], Y[j0:j1, i0:i1]
            ux, uy = b[0] - a[0], b[1] - a[1]
            span = ux * ux + uy * uy
            t = np.zeros(sx.shape) if span <= 1e-12 else np.clip(((sx - a[0]) * ux + (sy - a[1]) * uy) / span, 0, 1)
            h[j0:j1, i0:i1] |= np.hypot(sx - a[0] - t * ux, sy - a[1] - t * uy) <= half + 1e-9
    return h


def wall_corner(p, off):
    """p가 바깥 벽 두 개의 가장자리 선이 만나는 안쪽 모서리인가."""
    near_x = min(abs(p[0] - (x0 + off)), abs(p[0] - (x1 - off))) < 1e-6
    near_y = min(abs(p[1] - (y0 + off)), abs(p[1] - (y1 - off))) < 1e-6
    return near_x and near_y


def round_wall_corners(pts, radius, off):
    """벽-벽 안쪽 모서리 점만 반지름 radius 원호로 바꾼다(다른 꺾임은 그대로)."""
    out = [pts[0]]
    lengths = [math.dist(p, q) for p, q in pairwise(pts)]
    for i in range(1, len(pts) - 1):
        if radius > 0 and wall_corner(pts[i], off):
            out += C._corner_arc(pts[i - 1], pts[i], pts[i + 1], lengths[i - 1], lengths[i], radius, C.ARC_STEP_M)
        else:
            out.append(pts[i])
    out.append(pts[-1])
    return out


plan = C.make_plan(site, C.Params(edge_gap_m=GAP))
off = C.body_half_width() + GAP
corners = [(k, p) for k, e in enumerate(plan.edges) for p in e[1:-1] if wall_corner(p, off)]
print(f"edge offset {off:.3f} m, wall-wall inside corners: {corners}")
area = floor.sum() * RES * RES
lines = hit(plan.paths()) & floor
base = hit(plan.edge_paths()) & floor
print(f"HALL floor {area:.4f} m2; gap {GAP} with edge, sharp corner {base.sum() * RES * RES / area:.4f}")
for radius in (0.10, 0.12, 0.15):
    edges = [round_wall_corners(e, radius, off) for e in plan.edges]
    paths = plan.paths()[:-1]
    for k, pts in enumerate(edges):
        paths += [plan.edge_transits[k][2], pts]
    paths.append(plan.edge_transits[-1][2])
    cov = hit(paths) & floor
    # 원호 위에서 벽과 방향 차가 PICK_DEG 안인 점의 벽 틈: 가장자리 선보다 r(1-cos 15도)까지 멀다
    extra = radius * (1 - math.cos(math.radians(PICK_DEG)))
    lost = (base & ~cov).sum() * RES * RES
    print(f"r {radius:.2f}: coverage {cov.sum() * RES * RES / area:.4f} (sharp {base.sum() * RES * RES / area:.4f}), "
          f"lost {lost * 1e4:.1f} cm2, picked-arc gap up to +{extra * 1000:.1f} mm "
          f"({(GAP + extra) * 1000:.1f} mm), w at v 0.05 = {0.05 / radius:.2f} rad/s")
