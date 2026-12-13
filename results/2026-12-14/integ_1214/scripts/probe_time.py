import math, sys, time
from dataclasses import replace
sys.path.insert(0, "test")
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.routes import Route
from test_zone_cleaning import CLEANER_NAME, World
w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=replace(load_params(), clean_conflict="predict"))
w.step()
t, site = w.t, w.site
me, other = t._robots[CLEANER_NAME], t._robots["pode1"]
print({n: site.node_pose(n) for n in ("E-2", "E-3", "GAP_S", "Q2", "Q1")})
w.pos["pode1"] = (0.40, 0.24); w.step()
other.route = Route("W", [site.edge("E-2", "E-3"), site.edge("E-3", "Q2"), site.edge("Q2", "Q1"), site.edge("Q1", "W")])
job = w.job
band = t._clean_band(other, full=True)
print("band", [tuple(round(v, 3) for v in q) for q in band])
for k, (a, b) in enumerate(job.segs):
    gap = min(math.dist(b, q) for q in band)
    from fleet_core.traffic.zone.cleaning import _path_gap
    g = _path_gap(b, band)
    t0 = time.perf_counter()
    me.x, me.y = b
    leg = t._clean_yield_leg(me, other)
    dt = time.perf_counter() - t0
    print(k, "end", b, f"gap {g:.3f}", "in band" if g <= t._band_reach() else "", "yield", None if leg is None else tuple(round(v, 3) for v in leg.points[-1]), f"{dt*1000:.0f} ms")
