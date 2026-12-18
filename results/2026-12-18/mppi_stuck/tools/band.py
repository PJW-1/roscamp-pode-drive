#!/usr/bin/env python3
"""band.py <판 폴더> <로봇>: 그 로봇이 진열대 · 벽에 닿은(거리 0 이하) 자세마다, 몸이 진열대 · 벽에 가장 가까운 점이
시뮬 스캔 거르개 띠(fleet_setup.narrow_strips(v7, 0.05, aisles=True), 3대 판 기본) 안인지 적는다(plan.md 4절 기준 2).
몸 다각형의 꼭짓점과 진열대 · 벽 사각형의 꼭짓점 가운데 서로 가장 가까운 쌍의 가운데를 닿은 점으로 본다."""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "gz"), str(HERE.parents[3] / "tools/nav_bench")]
import judge as jg  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402
from fleet_gz_sim.fleet_setup import narrow_strips  # noqa: E402

folder, robot = Path(sys.argv[1]), sys.argv[2]
strips = [tuple(map(float, s.split(","))) for s in narrow_strips(load_fleet_map("v7"), 0.05, aisles=True).split("; ")]
truth, _ = jg.read_bag(folder)
body, statics = mt.footprint(), mt.arena_rects()
hits = []
for t, x, y, yaw in truth[robot] + jg.dense(truth[robot]):
    if isinstance(t, int):
        t *= 0.02
    poly = mv.to_world(body, x, y, yaw)
    for rect in statics:
        if mv.poly_dist(poly, rect) <= 0.0:
            a, b = min(((p, q) for p in poly for q in rect), key=lambda pq: math.dist(*pq))
            px, py = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            inside = any(x0 <= px <= x1 and y0 <= py <= y1 for x0, y0, x1, y1 in strips)
            hits.append((t, px, py, inside))
print(f"{folder.name} {robot}: {len(hits)} contact poses")
for t, px, py, inside in hits[:20]:
    print(f"  t {t:.2f} at ({px:.3f}, {py:.3f}) {'inside' if inside else 'OUTSIDE'} the scan-filter band")
print("verdict:", "no contact" if not hits else "all inside the band" if all(h[3] for h in hits) else "some outside the band")
