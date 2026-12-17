"""reverse9.py: 아홉 판에서 pode3이 남쪽 상자 서쪽 주머니(x 0.68 ~ 0.80, y 0.15 ~ 0.32) 안에서 후진한 구간(cmd v < −0.01)과
그 앞뒤 진열대 남서(shelf_SW) 틈을 적고, 그때 주차한 다른 로봇의 참 자리를 적는다."""
import bisect, math, os, pickle, sys
from pathlib import Path
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))
REPO = Path(__file__).resolve().parents[4]; sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt, movers as mv
BODY = mt.footprint(); SW = mt.arena_rects()[5]
for run in ("lattice_1", "lattice_2", "lattice_3", "navfn_1", "navfn_2", "navfn_3", "smac4_1", "smac4_2", "smac4_3"):
    D = pickle.load(open(f"{CC}/{run}.pkl", "rb")); S = pickle.load(open(f"{CC}/{run}.st.pkl", "rb"))["pode3", "sim/truth"]
    tr = D["truth"]["pode3"]; tt = [p[0] for p in tr]; t0 = tt[0]; recv = [r[1] for r in S]
    near = lambda t: tr[min(max(bisect.bisect_left(tt, t), 0), len(tr) - 1)]
    inside = lambda p: 0.68 <= p[1] <= 0.80 and 0.15 <= p[2] <= 0.32
    segs = []
    for t, v, w in D["cmd"]["pode3"]:
        p = near(t)
        if v >= -0.01 or not inside(p): continue
        g = mv.poly_dist(mv.to_world(BODY, p[1], p[2], p[3]), SW)
        if segs and t - segs[-1]["t1"] < 0.3: s = segs[-1]; s.update(t1=t, g1=g, q=p); s["gmin"] = min(s["gmin"], g)
        else: segs.append(dict(t0=t, t1=t, g0=g, g1=g, gmin=g, p=p, q=p))
    dwell = sum(1 for p in tr if inside(p)) * 0.04
    print(f"{run}: in pocket ~{sum(b[0]-a[0] for a, b in zip(tr, tr[1:]) if inside(a) and b[0]-a[0] < 1):.1f} s, reverse segments {len(segs)}")
    for s in segs:
        if s["t1"] - s["t0"] < 0.1: continue
        k = min(bisect.bisect_left(recv, s["t0"]), len(S) - 1)
        oth = " ".join(f"{r} ({near_o[1]:.3f},{near_o[2]:.3f})" for r in ("pode1", "pode2") for near_o in [min(D["truth"][r], key=lambda q: abs(q[0] - s["t0"]))])
        print(f"   sim {S[k][0]:7.2f} {s['t1']-s['t0']:4.2f} s moved {math.dist(s['p'][1:3], s['q'][1:3])*1000:4.0f} mm shelf_SW gap {s['g0']*1000:5.1f} -> {s['g1']*1000:5.1f} mm (min {s['gmin']*1000:.1f}) at ({s['p'][1]:.3f},{s['p'][2]:.3f}) yaw {math.degrees(s['p'][3]):.0f} | {oth}")
