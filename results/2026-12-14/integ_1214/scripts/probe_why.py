"""줄 10 끝 함정: 비킬 점 후보가 왜 빠지는지 거리 순 앞 25개의 까닭."""
import math, sys
from dataclasses import replace
from itertools import pairwise
sys.path.insert(0, "test")
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.routes import Route
from fleet_core.traffic.zone.cleaning import _path_gap, YIELD, SHARED
from fleet_core.traffic.zone.cleaning import point_segment_distance, segments_cross
from test_zone_cleaning import CLEANER_NAME, World

w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=replace(load_params(), clean_conflict="predict"))
w.step()
t, site, p = w.t, w.site, w.params
me, other = t._robots[CLEANER_NAME], t._robots["pode1"]
w.pos[CLEANER_NAME] = (1.6625, 0.2875); w.pos["pode1"] = site.node_pose("Q2"); w.step()
me.yaw = math.pi
t.grants.take(CLEANER_NAME, [], ["Q1"])
other.route = Route("W", [site.edge("Q2", "Q1"), site.edge("Q1", "W")], done=0, granted=0)
t.grants.note_waiting("pode1", ("Q1",))
plan = t._clean_plan
here, pos = (me.x, me.y), (other.x, other.y)
band = t._clean_band(other, full=True) or [pos]
print("band", [tuple(round(v, 3) for v in q) for q in band])
reach = t._band_reach(); print("reach", reach, "margin", p.clean_yield_margin_m)
ahead = t._band_ahead(band)
steps = plan.steps(here)
js, iz = plan.free.nonzero()
ranked = sorted((float(steps[j, i]), math.dist(here, q), q) for j, i in zip(js, iz)
                if math.isfinite(steps[j, i]) for q in [(float(plan.grid.xs[i]), float(plan.grid.ys[j]))])
print("free cells reachable", len(ranked))
u = t._clean_travel(me, other)
body, start_gap = 2 * p.footprint_radius_m, math.dist(here, pos)
seen = 0
for st, d, q in ranked:
    why = ""
    if _path_gap(q, band) <= reach + p.clean_yield_margin_m: why = f"in band {_path_gap(q, band):.3f}"
    elif t._beside_unheld_node(q, reach): why = "beside unheld node"
    else:
        try:
            sent, checked = plan.way(here, q)
        except ValueError:
            why = "no way"
        else:
            if len(sent) < 2 or not plan.clear(checked): why = "not clear"
            elif len(ahead) >= 2 and any(segments_cross(a, b, c, e) for a, b in pairwise(sent) for c, e in pairwise(ahead)): why = "crosses ahead"
            elif min(point_segment_distance(pos, a, b) for a, b in pairwise(sent)) < min(body, start_gap) - 1e-6:
                why = f"passes {min(point_segment_distance(pos, a, b) for a, b in pairwise(sent)):.3f} from pode1"
            else:
                leg = t._leg(YIELD, "clean_yield", sent, None)
                bad = [n for n in leg.nodes if site.nodes[n].zone is None or site.zones[site.nodes[n].zone].kind != SHARED]
                if bad: why = f"non-shared {bad}"
                else: why = f"OK along={t._along_its_way(here, q, u)} nodes={leg.nodes}"
    if why.startswith("in band") and seen > 6:
        continue
    seen += 1
    print(f"{st:6.2f} ({q[0]:.3f},{q[1]:.3f}) {why}")
    if seen > 30: break
