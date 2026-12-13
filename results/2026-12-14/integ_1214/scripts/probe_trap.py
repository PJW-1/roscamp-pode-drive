"""run 3 장면: 청소 로봇이 줄 10 끝(1.6625, 0.2875)에 서서 Q1을 쥐고, pode1은 Q2에 서서 Q1을 기다린다."""
import math, sys
from dataclasses import replace
sys.path.insert(0, "test")
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.routes import Route
from test_zone_cleaning import CLEANER_NAME, World

for mode in ("hold", "predict"):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=replace(load_params(), clean_conflict=mode))
    w.step()
    t, site = w.t, w.site
    me, other = t._robots[CLEANER_NAME], t._robots["pode1"]
    w.pos[CLEANER_NAME] = (1.6625, 0.2875)
    w.pos["pode1"] = site.node_pose("Q2")
    w.step()
    me.yaw = math.pi
    ok = t.grants.take(CLEANER_NAME, [], ["Q1"])
    other.route = Route("W", [site.edge("Q2", "Q1"), site.edge("Q1", "W")], done=0, granted=0)
    t.grants.note_waiting("pode1", ("Q1",))
    print("==", mode, "took Q1", ok, "holder", t.grants.node_holder("Q1"))
    print("strip", [tuple(round(v, 3) for v in p) for p in t._clean_strip(other)])
    print("yield ahead_ok=False", t._clean_yield_leg(me, other, ahead_ok=False))
    print("yield", t._clean_yield_leg(me, other))
    print("backup", t._clean_backup_leg(me, other))
    job = w.job
    print("make_way", t._clean_make_way(me, other, "probe"))
    for e in w.out[-6:]:
        print("  ", getattr(e, "code", type(e).__name__), getattr(e, "detail", ""))
    print("leg", job.leg and (job.leg.kind, job.leg.target, [tuple(round(v, 3) for v in p) for p in job.leg.points]))
