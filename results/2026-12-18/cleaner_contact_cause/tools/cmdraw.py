"""cmdraw.py <판> <로봇> <시작 rel> <끝 rel>: cmd_vel 원자료 + 그 순간 참 w, 전역 길 첫 방향(0.15 m 표본점) 대비 yaw 차이"""
import bisect, math, os, pickle, sys
run, robot, a, b = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
D = pickle.load(open((CC + f"/{run}.pkl"), "rb"))
t0 = D["truth"]["pode3"][0][0]
tr = D["truth"][robot]; tt = [r[0] for r in tr]
plans = D["plan"][robot]; pt = [p[0] for p in plans]
last_plan = None
for c in D["cmd"][robot]:
    if not (t0 + a <= c[0] <= t0 + b): continue
    k = min(max(bisect.bisect_left(tt, c[0]), 1), len(tr) - 1); p = tr[k]
    j = bisect.bisect_right(pt, c[0]) - 1
    note = ""
    if j >= 0:
        path = plans[j][1]; s = path[0]
        q = next((q for q in path[1:] if math.dist(q, s) >= 0.15), path[-1])
        h = math.atan2(q[1] - p[2], q[0] - p[1])
        err = math.degrees(math.remainder(h - p[3], math.tau))
        note = f"plan@{plans[j][0]-t0:.2f} sample ({q[0]:.3f},{q[1]:.3f}) heading err {err:+6.1f}"
    shim = "SHIM?" if c[1] == 0.0 and c[2] != 0.0 else ""
    print(f"{c[0]-t0:7.3f} cmd v {c[1]:+.3f} w {c[2]:+.3f} | truth ({p[1]:.3f},{p[2]:.3f}) yaw {math.degrees(p[3]):7.1f} w {p[5]:+.3f} | {note} {shim}")
