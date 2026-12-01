"""edge 2가 멈춘 자리에서 앞으로 마치는 다리(지금 자리 → 끝 재연결 점)가 쓸기 검사에 왜 걸리는지.
python3 edge2_finish_check.py. 멈춘 자리는 이번 판 RetreatCmd 경로의 첫 점(관제가 본 자세)이다.
_clean_edge_finish와 같게 [here, *trail[i+1:]]를 만들어 coverage.edge_clear로 검사하고, 쓸기 자세마다
넓힌 발자국(edge_correction_m)의 바깥 벽 최소 틈을 낸다."""
import math

from fleet_core import coverage as C
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.geometry import point_segment_distance

plan = C.make_plan(load_fleet_map("v7"))
followed = C.plan_followed(plan)
trail = plan.edges[2]
print("edge 2 trail", [(round(x, 4), round(y, 4)) for x, y in trail])
stops = {"1_on": (1.8903, 0.2519), "2_off": (1.8933, 0.2571), "3_off": (1.8979, 0.2550), "4_on": (1.8950, 0.2374),
         "5_on": (1.8985, 0.2472), "6_off": (1.8990, 0.2533)}
for run, here in stops.items():
    if here is None:
        continue
    i = min(range(len(trail) - 1), key=lambda j: point_segment_distance(here, trail[j], trail[j + 1]))
    pts = [here, *trail[i + 1:]]
    ok = C.edge_clear(plan.grid, pts, plan.params, followed)
    poly = C._widened(plan.params.edge_correction_m)
    worst = math.inf
    for x, y, yaw in C._poses_along(C.rounded(C._dedup(pts), plan.params.turn_radius_m), C.SWEEP_STEP_M):
        c, s = math.cos(yaw), math.sin(yaw)
        body = [(x + c * px - s * py, y + s * px + c * py) for px, py in poly]
        g = min(C._wall(plan.grid.box, q) for q in body)
        if g < worst:
            worst, at = g, (round(x, 3), round(y, 3), round(math.degrees(yaw), 1))
    print(f"{run}: here {here} seg {i} finish pts {len(pts)} edge_clear {ok}; "
          f"widened body worst wall gap {worst * 1000:.1f} mm at {at}; "
          f"on_edge-ish: centre to E wall {(plan.grid.box[2] - here[0]) * 1000:.1f} mm")
