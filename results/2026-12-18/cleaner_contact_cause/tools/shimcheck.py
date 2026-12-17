"""shimcheck.py <판> <시작 rel> <끝 rel>: pode3 cmd 시각마다 RotationShim 1 s 앞 회전 검사를 흉내 내
(지금 w에서 3.2로 ±1.0까지, 남은 오차 0.5 rad 전까지) 쓸고 지나간 발자국과 장애물의 최소 거리를 잰다.
상대 로봇은 두 로봇의 AMCL 보정을 넣은 자리(컨트롤러가 보는 자리), 상자 · 진열대는 참 자리(스캔으로 보는 자리)."""
import bisect, math, os, pickle, sys
from pathlib import Path
import yaml
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools/nav_bench")); sys.path.insert(0, str(REPO / "pode/pode_peer_obstacles"))
import metrics as mt, movers as mv
from pode_peer_obstacles.body import FOOTPRINT, MARGIN_M, CENTRE_M, RADIUS_M
run, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
D = pickle.load(open((CC + f"/{run}.pkl"), "rb")); S = pickle.load(open((CC + f"/{run}.st.pkl"), "rb"))
BODY = mt.footprint(); names = ["wall_S", "wall_N", "wall_W", "wall_E", "shelf_A", "shelf_SW", "shelf_SE", "div_1", "div_2"]
OBS = dict(zip(names, mt.arena_rects()))
ob = yaml.safe_load((REPO / f"results/2026-12-17/planner/orders/out/{run}/obstacles.yaml").read_text()); lx, ly = ob["size_m"][:2]
for n, (x, y) in ob["boxes"].items(): OBS["box_" + n] = mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2)
t0 = D["truth"]["pode3"][0][0]
def interp(tr, t, ks):
    ts = [r[0] for r in tr]; i = min(max(bisect.bisect_left(ts, t), 1), len(tr) - 1); u_, v_ = tr[i-1], tr[i]
    u = 0.0 if v_[0] == u_[0] else max(0., min(1., (t - u_[0]) / (v_[0] - u_[0])))
    return (u_[ks[0]] + u*(v_[ks[0]]-u_[ks[0]]), u_[ks[1]] + u*(v_[ks[1]]-u_[ks[1]]), u_[ks[2]] + u*math.remainder(v_[ks[2]]-u_[ks[2]], math.tau))
def truth(r, t): return interp(D["truth"][r], t, (1, 2, 3))
def correction(r, t):
    """t까지의 마지막 AMCL(머리 시각)에서 참 자세 -> 믿는 자세 변환 (dyaw, 회전 중심 참, 믿는)"""
    st = S[(r, "sim/truth")]; k = min(range(len(st)), key=lambda i: abs(st[i][1] - t)); ts = st[k][0] + (t - st[k][1])
    am = [q for q in S[(r, "amcl_pose")] if q[0] <= ts]
    if not am: return None
    s, _, ax, ay, ayaw = am[-1]; tx, ty, tyaw = interp(st, s, (2, 3, 4)); return tx, ty, ax, ay, ayaw - tyaw
def believed(r, t):
    c = correction(r, t); x, y, yaw = truth(r, t)
    if c is None: return x, y, yaw
    tx, ty, ax, ay, d = c; rx, ry = x - tx, y - ty
    return ax + math.cos(d)*rx - math.sin(d)*ry, ay + math.sin(d)*rx + math.cos(d)*ry, yaw + d
def rel(p, q):  # q를 p 틀에서
    dx, dy = q[0]-p[0], q[1]-p[1]; c, s = math.cos(-p[2]), math.sin(-p[2]); return c*dx-s*dy, s*dx+c*dy, q[2]-p[2]
PAD = [(x - CENTRE_M, y) for x, y in FOOTPRINT]; n = [math.hypot(x, y) for x, y in PAD]
PEER_FOOT = [((x - CENTRE_M) * (1 + MARGIN_M / k) + CENTRE_M, y * (1 + MARGIN_M / k)) for (x, y), k in zip(FOOTPRINT, n)]
DISC = [(CENTRE_M + RADIUS_M * math.cos(u * math.tau / 36), RADIUS_M * math.sin(u * math.tau / 36)) for u in range(36)]
plans = D["plan"]["pode3"]; pt = [p[0] for p in plans]
dt, acc = 0.05, 3.2
for c in D["cmd"]["pode3"]:
    t = c[0]
    if not (t0 + a <= t <= t0 + b): continue
    me_true, me_bel = truth("pode3", t), believed("pode3", t)
    j = bisect.bisect_right(pt, t) - 1; path = plans[j][1]; s = path[0]
    q = next((q for q in path[1:] if math.dist(q, s) >= 0.15), path[-1])
    err = math.remainder(math.atan2(q[1]-me_bel[1], q[0]-me_bel[0]) - me_bel[2], math.tau)
    k = min(max(bisect.bisect_left([r[0] for r in D["truth"]["pode3"]], t), 1), len(D["truth"]["pode3"])-1); w0 = D["truth"]["pode3"][k][5]
    sgn = 1.0 if err > 0 else -1.0
    w = max(w0 - acc*dt, min(w0 + acc*dt, sgn * 1.0))
    # 로컬 지도에서 본 장애물(로봇 틀 -> 참 자세 기준으로 둠)
    shapes = {}
    for n, r in OBS.items(): shapes[n] = [mv.to_world([v], 0, 0, 0)[0] for v in r]  # 참 좌표 그대로
    for o in ("pode1", "pode2"):
        rx, ry, ryaw = rel(me_bel, believed(o, t))  # 컨트롤러가 보는 상대 자리
        base = (me_true[0] + math.cos(me_true[2])*rx - math.sin(me_true[2])*ry, me_true[1] + math.sin(me_true[2])*rx + math.cos(me_true[2])*ry, me_true[2] + ryaw)
        shapes[o + "/foot"] = mv.to_world(PEER_FOOT, *base); shapes[o + "/disc"] = mv.to_world(DISC, *base)
    best = {n: (9.9, 0) for n in shapes}; sim = 0.0
    remaining = abs(err) - 0.5
    while sim < 1.0:
        sim += dt; yaw = me_true[2] + w * sim
        if math.remainder(me_true[2] - yaw, math.tau) >= remaining: break
        body = mv.to_world(BODY, me_true[0], me_true[1], yaw)
        for n, poly in shapes.items():
            d = mv.poly_dist(body, poly)
            if d < best[n][0]: best[n] = (d, math.degrees(yaw))
    now = mv.to_world(BODY, *me_true)
    near = sorted(((d, n, y) for n, (d, y) in best.items() if d < 0.05), key=lambda z: z[0])[:5]
    kind = "SHIM" if c[1] == 0.0 and abs(c[2]) > 0 else ("RAMP/MPPI" if c[1] != 0 else "zero")
    print(f"{t-t0:7.2f} {kind:9s} cmd ({c[1]:+.3f},{c[2]:+.3f}) err {math.degrees(err):+6.1f} | " + "; ".join(f"{n} {d*1000:.0f} mm @yaw {y:.0f}" for d, n, y in near))
