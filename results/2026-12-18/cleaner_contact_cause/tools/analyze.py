"""analyze.py <판> <상대: shelf_SW|pode1|...> <창 시작 rel s> <창 끝 rel s>
접촉 창에서: 판정 다각형 · Gazebo 윤곽 깊이(5 ms), AMCL(머리 시각) 차이와 그 자세로 본 틈, 그때 전역 길 · 전역 코스트맵."""
import bisect, math, os, pickle, sys
from pathlib import Path
import yaml
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt, movers as mv
from outline import H as GZ
run, other, a, b = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
D = pickle.load(open((CC + f"/{run}.pkl"), "rb"))
S = pickle.load(open((CC + f"/{run}.st.pkl"), "rb"))
BODY = mt.footprint()
names = ["wall_S", "wall_N", "wall_W", "wall_E", "shelf_A", "shelf_SW", "shelf_SE", "div_1", "div_2"]
RECT = dict(zip(names, mt.arena_rects()))
t0 = D["truth"]["pode3"][0][0]

def sat(p, q):
    best = math.inf
    for poly in (p, q):
        for u, v in zip(poly, poly[1:] + poly[:1]):
            nx, ny = v[1] - u[1], u[0] - v[0]; n = math.hypot(nx, ny); nx, ny = nx / n, ny / n
            pp = [x * nx + y * ny for x, y in p]; qq = [x * nx + y * ny for x, y in q]
            best = min(best, min(max(pp), max(qq)) - max(min(pp), min(qq)))
    return best
def gap(p, q):
    d = mv.poly_dist(p, q)
    return d if d > 0 else -max(0.0, sat(p, q))
def interp(track, t, k0=1, kx=2, ky=3, kyaw=4):
    ts = [r[k0 - 1] for r in track]
    i = min(max(bisect.bisect_left(ts, t), 1), len(track) - 1); u_, v_ = track[i - 1], track[i]
    u = 0.0 if v_[k0 - 1] == u_[k0 - 1] else max(0.0, min(1.0, (t - u_[k0 - 1]) / (v_[k0 - 1] - u_[k0 - 1])))
    return (u_[kx - 1] + u * (v_[kx - 1] - u_[kx - 1]), u_[ky - 1] + u * (v_[ky - 1] - u_[ky - 1]),
            u_[kyaw - 1] + u * math.remainder(v_[kyaw - 1] - u_[kyaw - 1], math.tau))
tr = D["truth"]["pode3"]  # (recv, x, y, yaw, v, w)
def pose(robot, t):  # 받은 시각 기준 참 자세
    return interp(D["truth"][robot], t, 1, 2, 3, 4)
def obstacle(t, shape):
    if other in RECT: return RECT[other]
    return mv.to_world(shape, *pose(other, t))

# (a) 깊이: 5 ms
rows = []
t = t0 + a
while t <= t0 + b:
    x, y, yaw = pose("pode3", t)
    rows.append((t, x, y, yaw, gap(mv.to_world(BODY, x, y, yaw), obstacle(t, BODY)), gap(mv.to_world(GZ, x, y, yaw), obstacle(t, GZ))))
    t += 0.005
jp = min(rows, key=lambda r: r[4]); gz = min(rows, key=lambda r: r[5])
inside = [r for r in rows if r[4] <= 0]
print(f"[a] judge polygon: min gap {jp[4]*1000:+.2f} mm at {jp[0]-t0:.3f} s (contact span {inside[0][0]-t0:.3f}..{inside[-1][0]-t0:.3f} s, {len(inside)*5} ms)" if inside else f"[a] judge polygon: min gap {jp[4]*1000:+.2f} mm at {jp[0]-t0:.3f}")
gin = [r for r in rows if r[5] <= 0]
print(f"[a] gazebo outline: min gap {gz[5]*1000:+.2f} mm at {gz[0]-t0:.3f} s" + (f" (overlap {len(gin)*5} ms)" if gin else " (no overlap)"))
T = jp[0]
x, y, yaw = jp[1:4]
print(f"    pode3 truth at {T-t0:.3f}: ({x:.4f},{y:.4f}) yaw {math.degrees(yaw):.1f}")
if other not in RECT:
    ox, oy, oyaw = pose(other, T); print(f"    {other} truth: ({ox:.4f},{oy:.4f}) yaw {math.degrees(oyaw):.1f}")

# 받은 시각 -> 시뮬 시각
st3 = S[("pode3", "sim/truth")]  # (stamp, recv, x, y, yaw)
k = min(range(len(st3)), key=lambda i: abs(st3[i][1] - T)); Tsim = st3[k][0] + (T - st3[k][1])
print(f"    sim time at contact ~ {Tsim:.3f} s")

# (b) AMCL(머리 시각)
def amcl_view(robot):
    am = [r for r in S[(robot, "amcl_pose")] if r[0] <= Tsim]
    if not am: return None
    s, _, ax, ay, ayaw = am[-1]
    tx, ty, tyaw = interp(S[(robot, "sim/truth")], s, 1, 3, 4, 5)
    # 지도 보정 = AMCL 자세 o 참 자세^-1 (그 뒤 오도메트리는 참과 같다고 둠)
    dyaw = math.remainder(ayaw - tyaw, math.tau)
    print(f"[b] {robot} last AMCL stamp {s:.3f} ({Tsim - s:.2f} s before): amcl ({ax:.4f},{ay:.4f},{math.degrees(ayaw):.1f}) truth ({tx:.4f},{ty:.4f},{math.degrees(tyaw):.1f}) d ({ax-tx:+.4f},{ay-ty:+.4f}) dyaw {math.degrees(dyaw):+.2f}")
    return (tx, ty, tyaw, ax, ay, ayaw)
def believed(robot, corr, t):
    tx, ty, tyaw, ax, ay, ayaw = corr
    px, py, pyaw = pose(robot, t)
    dyaw = ayaw - tyaw; c, s = math.cos(dyaw), math.sin(dyaw)
    rx, ry = px - tx, py - ty
    return (ax + c * rx - s * ry, ay + s * rx + c * ry, pyaw + dyaw)
c3 = amcl_view("pode3")
co = amcl_view(other) if other not in RECT else None
if c3:
    bx, by, byaw = believed("pode3", c3, T)
    ob = RECT[other] if other in RECT else (mv.to_world(BODY, *believed(other, co, T)) if co else None)
    print(f"    pode3 as the controller saw it at contact: ({bx:.4f},{by:.4f}) yaw {math.degrees(byaw):.1f}; judge-polygon gap to {other}" + (" (its AMCL pose)" if co else "") + f": {gap(mv.to_world(BODY, bx, by, byaw), ob)*1000:+.1f} mm")
    if co:
        print(f"    and to {other}'s true body: {gap(mv.to_world(BODY, bx, by, byaw), mv.to_world(BODY, *pose(other, T)))*1000:+.1f} mm")

# (c) 전역 길
plans = [p for p in D["plan"]["pode3"] if p[0] <= T]
if plans:
    pt, path = plans[-1]
    ob = obstacle(T, BODY)
    dmin = min((mv.poly_dist([q], ob) if len(ob) else math.inf, i, q) for i, q in enumerate(path))
    near = min(range(len(path)), key=lambda i: math.dist(path[i], (x, y)))
    print(f"[c] last plan {T - pt:.2f} s before contact, {len(path)} poses, from ({path[0][0]:.3f},{path[0][1]:.3f}) to ({path[-1][0]:.3f},{path[-1][1]:.3f})")
    print(f"    path centre min distance to {other}: {dmin[0]*100:.1f} cm at pose {dmin[1]} ({dmin[2][0]:.3f},{dmin[2][1]:.3f}); pose nearest pode3 #{near} ({path[near][0]:.3f},{path[near][1]:.3f}), {math.dist(path[near], (x, y))*100:.1f} cm from pode3")
    seg = path[max(0, near - 3): near + 12: 3]
    print("    path near pode3:", " ".join(f"({q[0]:.3f},{q[1]:.3f})" for q in seg))
    # 길을 그 방향으로 따라갈 때 판정 다각형의 틈(길 위 몸, 길 접선 방향)
    lows = []
    for i in range(len(path) - 1):
        q, r = path[i], path[i + 1]
        h = math.atan2(r[1] - q[1], r[0] - q[0])
        lows.append((gap(mv.to_world(BODY, q[0], q[1], h), ob), i))
    lo = min(lows)
    print(f"    body (judge polygon) placed along the path tangent: min gap {lo[0]*1000:+.1f} mm at pose {lo[1]} ({path[lo[1]][0]:.3f},{path[lo[1]][1]:.3f})")
    allp = D["plan"]["pode3"]
    ix = [i for i, p in enumerate(allp) if p[0] <= T][-1]
    print("    plans around:", ", ".join(f"{allp[j][0]-t0:.2f}s({len(allp[j][1])})" for j in range(max(0, ix - 4), min(len(allp), ix + 3))))

# (d) 전역 코스트맵
g = [c for c in D["gcm"]["pode3"] if c[0] <= T]
if g:
    gt, res, w, h, ox_, oy_, data = g[-1]
    def cell(px, py):
        i, j = int((px - ox_) / res), int((py - oy_) / res)
        return data[j * w + i] if 0 <= i < w and 0 <= j < h else None
    def val(v): return "unknown" if v == 255 else v
    print(f"[d] global costmap {T - gt:.2f} s old, res {res}, size {w}x{h}, origin ({ox_:.2f},{oy_:.2f})")
    print(f"    cost at pode3 centre: {val(cell(x, y))}")
    wb = mv.to_world(BODY, x, y, yaw); ob = obstacle(T, BODY)
    deep = [q for q in wb if mv._inside(q, ob)] or [min(wb, key=lambda q: mv.poly_dist([q], ob))]
    for q in deep: print(f"    body vertex near/inside {other} at ({q[0]:.4f},{q[1]:.4f}): cost {val(cell(*q))}")
    xs = [q[0] for q in ob]; ys = [q[1] for q in ob]
    vals = [cell(xs[0] + (xs[1] - xs[0]) * 0, 0) for _ in []]
    inside_vals = []
    n = 0
    xx = min(xs)
    while xx <= max(xs):
        yy = min(ys)
        while yy <= max(ys):
            if mv._inside((xx, yy), ob):
                inside_vals.append(cell(xx, yy))
            yy += res / 2
        xx += res / 2
    from collections import Counter
    print(f"    cells inside {other}'s true outline: {Counter(val(v) for v in inside_vals).most_common(6)}")
