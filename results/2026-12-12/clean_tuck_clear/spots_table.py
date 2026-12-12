"""통로 끝 회전 검사 전 · 뒤의 붙어 설 자리 수와 버려진 자리(진단, 판정 아님).

같은 시작 자리 격자(0.02 m), 두 통로 방향, 두 몸 방향, sim 값으로 tuck.plan을 부른다.
'전'은 turn_gap 검사를 끈 plan(같은 코드에서 그 줄만 건너뜀), '뒤'는 지금 plan이다.
"""
import math
import sys
from collections import Counter

from fleet_core import tuck
from fleet_core.common.params import load_params
from fleet_core.coverage import Params
from fleet_core.fleet_map import load_fleet_map

STEP = 0.02
p = load_params()
radius = Params().robot_radius_m
real_turn_gap = tuck.turn_gap


def run(layout, check):
    site = load_fleet_map(layout)
    solids = tuple(dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves)))
    box = site.bounds()
    tuck.turn_gap = real_turn_gap if check else (lambda *a, **k: math.inf)
    starts, spots = 0, {}
    for i in range(round(box[2] / STEP) + 1):
        for j in range(round(box[3] / STEP) + 1):
            here = (round(i * STEP, 3), round(j * STEP, 3))
            for axis, yaws in ((0, (0.0, math.pi)), (1, (math.pi / 2, -math.pi / 2))):
                for yaw in yaws:
                    t = tuck.plan(solids, box, here, yaw, axis, clear=p.clean_tuck_clear_m, radius=radius,
                                  rows=p.clean_tuck_rows)
                    if t is not None:
                        starts += 1
                        spots.setdefault((round(t.spot[0], 3), round(t.spot[1], 3)), []).append((here, axis, yaw))
    tuck.turn_gap = real_turn_gap
    return solids, box, starts, spots


for layout in sys.argv[1:] or ("v7", "d2_shelf"):
    solids, box, s0, before = run(layout, False)
    _, _, s1, after = run(layout, True)
    lost = sorted(set(before) - set(after))
    print(f"== {layout} clear {p.clean_tuck_clear_m}: 시작 자리(성공 계획) {s0} -> {s1}, 서로 다른 설 자리 {len(before)} -> {len(after)}, 버려진 설 자리 {len(lost)}")
    worst = min((real_turn_gap(solids, box, s, enough=0.5), s) for s in after) if after else None
    print(f"   남은 자리 가장 작은 회전 틈 {worst[0]:.4f} at {worst[1]}" if worst else "   남은 자리 없음")
    groups = Counter()
    for s in lost:
        g = real_turn_gap(solids, box, s)
        axes = sorted({a for _, a, _ in before[s]})
        groups[(axes[0], round(s[1], 3) if axes[0] == 0 else round(s[0], 3))] += 1
        print(f"   버림 {s} 회전 틈 {g:+.4f} 통로 방향 {'x' if axes == [0] else 'y' if axes == [1] else axes} 시작 자리 {len(before[s])}개")
