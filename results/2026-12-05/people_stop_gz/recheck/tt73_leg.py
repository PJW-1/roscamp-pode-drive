"""TT-73 판 하나를 시간순으로 찍는다(손 확인용, 판정 도구 people_report.py의 함수를 그대로 쓴다).
줄: 판 시작부터 s, 로봇 참 x y yaw, 속도(0.2 s 창), 사람 x y, people_wait, 몸-사람 거리 m, 띠 안.
사용(w5-people 저장소 뿌리에서): python3 tt73_leg.py <leg json> [<간격 s>]"""
import json, sys
from bisect import bisect_right
from pathlib import Path
sys.path.insert(0, "tools/nav_bench")
import people_report as P
import metrics as mt
import movers as mv
cfg = mv.load("tools/nav_bench/people_stop.yaml")
body = mt.footprint()
rec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.4
t0, t1 = rec["t_start"], rec["t_end"]
truth = mt.within(rec["truth"], t0, t1)
people = [(i, cfg["movers"][n]) for i, n in enumerate(rec["movers_names"]) if n.startswith("p_")]
pw = mt.within(rec["people_wait"], t0, t1)
pwt = [p[0] for p in pw]
vel = dict(P.speeds(truth))
row = P.leg_people(rec, cfg, body)
print({k: row[k] for k in ("scenario", "repeat", "contacts", "person_min_m", "stop_s", "resume_s", "closer_m", "waits", "wait_s")})
last = -1e9
for t, x, y, yaw in truth:
    i, m = people[0]
    p = P.mover_at(rec, i, t)
    d = mv.poly_dist(mv.to_world(body, x, y, yaw), mv.mover_shape(m, p))
    z = P.in_zone((x, y, yaw), p, m.size[0])
    if t - last < step and d > 0.005:
        continue
    last = t
    k = bisect_right(pwt, t) - 1
    w = pw[k][1] if k >= 0 else None
    v = vel.get(t)
    print(f"{t - t0:6.2f} robot ({x:.3f},{y:.3f},{yaw:+.2f}) v {v if v is None else round(v, 3)} person ({p[0]:.3f},{p[1]:.3f}) wait {w} d {d:.3f} zone {z}")
