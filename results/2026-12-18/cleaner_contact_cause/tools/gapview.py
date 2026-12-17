"""gapview.py <판> <상대 로봇> <sim 시각...>: 참 자세로 잰 틈과, 두 로봇의 AMCL 보정을 넣어 pode3 컨트롤러가 본 틈, 두 위치 오차, 마지막 전역 길 중심에서 상대 몸까지 거리"""
import bisect, math, os, pickle, sys
from pathlib import Path
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt, movers as mv
run, other = sys.argv[1], sys.argv[2]
D = pickle.load(open((CC + f"/{run}.pkl"), "rb")); S = pickle.load(open((CC + f"/{run}.st.pkl"), "rb"))
BODY = mt.footprint()
def interp(tr, t, ks, kt=0):
    ts = [r[kt] for r in tr]; i = min(max(bisect.bisect_left(ts, t), 1), len(tr) - 1); u_, v_ = tr[i-1], tr[i]
    u = 0.0 if v_[kt] == u_[kt] else max(0., min(1., (t - u_[kt]) / (v_[kt] - u_[kt])))
    return (u_[ks[0]] + u*(v_[ks[0]]-u_[ks[0]]), u_[ks[1]] + u*(v_[ks[1]]-u_[ks[1]]), u_[ks[2]] + u*math.remainder(v_[ks[2]]-u_[ks[2]], math.tau))
def truth(r, s): return interp(S[(r, "sim/truth")], s, (2, 3, 4))
def bel(r, s):
    am = [q for q in S[(r, "amcl_pose")] if q[0] <= s]; x, y, yaw = truth(r, s)
    if not am: return (x, y, yaw), None
    q = am[-1]; tx, ty, tyaw = truth(r, q[0]); d = q[4] - tyaw; rx, ry = x - tx, y - ty
    return (q[2] + math.cos(d)*rx - math.sin(d)*ry, q[3] + math.sin(d)*rx + math.cos(d)*ry, yaw + d), s - q[0]
st = S[("pode3", "sim/truth")]
for s in map(float, sys.argv[3:]):
    a, o = truth("pode3", s), truth(other, s); (ab, age), (obx, oage) = bel("pode3", s), bel(other, s)
    g = mv.poly_dist(mv.to_world(BODY, *a), mv.to_world(BODY, *o)); gb = mv.poly_dist(mv.to_world(BODY, *ab), mv.to_world(BODY, *obx))
    k = min(range(len(st)), key=lambda i: abs(st[i][0] - s)); rt = st[k][1]
    pl = [p for p in D["plan"]["pode3"] if p[0] <= rt]
    pc = min((mv.poly_dist([q], mv.to_world(BODY, *obx)) for q in pl[-1][1]), default=None) if pl else None
    print(f"{run} sim {s:.2f}: true gap {g*1000:5.1f} mm | seen by pode3 {gb*1000:5.1f} mm | pode3 err ({ab[0]-a[0]:+.3f},{ab[1]-a[1]:+.3f},{math.degrees(ab[2]-a[2]):+.1f}) amcl age {age:.2f} s | {other} err ({obx[0]-o[0]:+.3f},{obx[1]-o[1]:+.3f},{math.degrees(obx[2]-o[2]):+.1f}) age {oage:.2f} s | path centre to seen {other} body {pc*100:.1f} cm")
