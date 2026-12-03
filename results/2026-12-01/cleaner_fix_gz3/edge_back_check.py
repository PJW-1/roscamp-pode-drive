"""v7 가장자리 다리마다 선 위에서 물러나는 길(CleanPlan.back_path)이 어느 후보인지, 꼭짓점의 벽 거리.
python3 edge_back_check.py (작업 폴더 fleet_core). 11.5 판 edge 2가 멈춘 여섯 자리(관제가 본 자세)도 본다."""
import math

from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.geometry import point_segment_distance
from fleet_core.traffic.zone.cleaning import CleanPlan

plan = CleanPlan(load_fleet_map("v7"))
box, reach = plan.grid.box, plan.grid.solid_reach
stops = {"1_on": (1.8903, 0.2519), "2_off": (1.8933, 0.2571), "3_off": (1.8979, 0.2550),
         "4_on": (1.8950, 0.2374), "5_on": (1.8985, 0.2472), "6_off": (1.8990, 0.2533)}


def show(name, trail, here):
    i = min(range(len(trail) - 1), key=lambda j: point_segment_distance(here, trail[j], trail[j + 1]))
    back = trail[i::-1]
    path = plan.back_path(here, back)
    cands = {"all_pushed": [here, *plan.off_walls(back)],
             "first_kept": [here, back[0], *plan.off_walls(back[1:])], "raw": [here, *back]}
    which = next(k for k, c in cands.items() if all(math.dist(p, q) < 1e-12 for p, q in zip(c, path, strict=False))
                 and len(c) == len(path))
    walls = [round(plan.cov._wall(box, p) * 1000, 1) for p in path]
    print(f"{name}: on_edge {plan.on_edge(here)} candidate {which} edge_clear {plan.edge_clear(path)} "
          f"vertex wall mm {walls} path {[(round(x, 3), round(y, 3)) for x, y in path]}")


print(f"solid_reach {reach * 1000:.1f} mm")
for run, here in stops.items():
    show(f"11.5 {run} edge 2", plan.edges[2], here)
for k, tr in enumerate(plan.edges):
    for name, (a, b), t in (("mid", (tr[1], tr[2]), 0.5), ("end", (tr[-3], tr[-2]), None)):
        if t is None:
            t = max(0.0, 1 - 0.01 / max(math.dist(a, b), 1e-9))
        show(f"edge {k} {name}", tr, (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
