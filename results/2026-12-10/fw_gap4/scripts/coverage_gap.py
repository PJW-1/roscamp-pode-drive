"""계획서 4절 숫자: 가장자리 목표 틈과 줄 간격에 따른 v7 청소 계획 요약과 덮는 범위.
  cd pc/fleet_core && PYTHONPATH=$PWD python3 ../../results/2026-12-10/fw_gap4/scripts/coverage_gap.py
계획은 coverage.make_plan(2.5 cm 격자) 그대로 짜고, 덮음만 5 mm 평가 격자로 다시 센다.
"""
import math
from itertools import pairwise

import numpy as np
from fleet_core import coverage as C
from fleet_core.fleet_map import load_fleet_map

RES = 0.005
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
    """경로들을 둥글게 바꾼 뒤 청소 폭이 지나간 평가 칸(coverage.covered_by와 같은 셈, 칸만 촘촘히)."""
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


area = floor.sum() * RES * RES
print(f"HALL floor (shelves out) {area:.4f} m2")
print("gap  spacing lines line_m edge_legs edge_m lap_edge_s cov_grid cov_grid_edge dropped")
for gap in (0.02, 0.03, 0.04, 0.05):
    for sp in ((0.075, 0.10, 0.125) if gap == 0.04 else (0.10,)):
        p = C.make_plan(site, C.Params(edge_gap_m=gap, line_spacing_m=sp))
        s = C.summary(p)
        print(gap, sp, s["lines"], s["line_length_m"], s["edge_legs"], s["edge_length_m"],
              s["lap_time_with_edge_s"], s["coverage_hall_floor"], s["coverage_hall_floor_with_edge"],
              len(p.edge_dropped))
lines = None
for gap in (0.03, 0.04, 0.05):
    p = C.make_plan(site, C.Params(edge_gap_m=gap))
    if lines is None:
        lines = hit(p.paths()) & floor
        print(f"5 mm: lines only {lines.sum() * RES * RES:.4f} m2 = {lines.sum() * RES * RES / area:.4f}")
    full = hit(p.edge_paths()) & floor
    print(f"5 mm: gap {gap} with edge {full.sum() * RES * RES:.4f} m2 = {full.sum() * RES * RES / area:.4f}, "
          f"edge adds {(full & ~lines).sum() * RES * RES:.4f} m2")
