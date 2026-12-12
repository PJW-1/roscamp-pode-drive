"""tuck.plan 한 번(turn_gap 포함)과 cleaning.py 비키기 한 번(두 방향)에 드는 시간(진단)."""
import math
import time

from fleet_core import tuck
from fleet_core.common.params import load_params
from fleet_core.coverage import Params
from fleet_core.fleet_map import load_fleet_map

site = load_fleet_map("v7")
solids = tuple(dict.fromkeys(tuple(r) for r in (*site.shelves, *site.sim_shelves)))
box = site.bounds()
p = load_params()
kw = {"clear": p.clean_tuck_clear_m, "radius": Params().robot_radius_m, "rows": p.clean_tuck_rows}
heres = [(1.30, 0.2375), (1.75, 0.258), (1.845, 0.258), (0.553, 0.20), (1.85, 0.15)]
for here in heres:
    n = 20
    t0 = time.perf_counter()
    for _ in range(n):
        r = [tuck.plan(solids, box, here, 0.0, axis, **kw) for axis in (0, 1)]
    dt = (time.perf_counter() - t0) / n
    t0 = time.perf_counter()
    for _ in range(n):
        tuck.turn_gap(solids, box, (here[0], 0.258))
    tg = (time.perf_counter() - t0) / n
    print(f"here {here}: two-axis plan {dt * 1000:.1f} ms, turn_gap {tg * 1000:.1f} ms, spots {[None if x is None else x.spot for x in r]}")
