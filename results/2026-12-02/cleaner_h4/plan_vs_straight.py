"""헤드리스에서 보고된 길이 곧은 선과 얼마나 다른가: python3 plan_vs_straight.py <layout> <seed...>

H4를 켠 판에서 운반 로봇이 알린 길마다 (조각의 시작 지점 -> 끝 지점, 곧은 선(알릴 때 자리 -> 조각 edge 끝점들)에서
가장 먼 거리 m)를 모아, 다리별로 수 · 가운데 값 · 최대와 0.235 m(띠 반폭 + 몸 반지름)를 넘은 수를 낸다.
"""
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "pc/fleet_core"), str(REPO / "sim/fake_robots")]
from fake_robots.world.world import ZoneWorld  # noqa: E402
from fleet_core.fleet_map.geometry import point_segment_distance  # noqa: E402

layout, seeds = sys.argv[1], [int(s) for s in sys.argv[2:]]
by = defaultdict(list)
for seed in seeds:
    w = ZoneWorld(layout=layout, seed=seed, robots={"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"},
                  overrides={"clean_band_from_plan": True}, cleaners=("pode3",))
    real = w.manager.on_move_plan

    def spy(robot, order_id, seq_id, points, real=real, w=w):
        real(robot, order_id, seq_id, points)
        if not points:
            return
        m = w.manager.traffic._robots[robot]
        mo, route = m.move_order, m.route
        cut = next((c for c in mo.cuts if c[0] == seq_id), None) if mo and mo.id == order_id else None
        if cut is None:
            return
        edges = route.edges[cut[1]:cut[2]]
        line = [tuple(points[0]), *(tuple(e.points[-1]) for e in edges)]
        off = max(min(point_segment_distance(p, a, b) for a, b in zip(line, line[1:])) for p in points)
        by[f"{edges[0].a}->{'->'.join(e.b for e in edges)}"].append(off)

    w.manager.on_move_plan = spy
    while w.t < 400 and not w.orders_done():
        w.step()
print(f"| 다리(조각) | 보고 수 | 곧은 선에서 벗어난 거리 가운데 값 m | 최대 m | 0.235 m 넘은 수 |\n|---|---|---|---|---|")
for leg, offs in sorted(by.items(), key=lambda kv: -max(kv[1])):
    print(f"| {leg} | {len(offs)} | {st.median(offs):.3f} | {max(offs):.3f} | {sum(o > 0.235 for o in offs)} |")
allv = [o for v in by.values() for o in v]
print(f"| 합 | {len(allv)} | {st.median(allv):.3f} | {max(allv):.3f} | {sum(o > 0.235 for o in allv)} |")
