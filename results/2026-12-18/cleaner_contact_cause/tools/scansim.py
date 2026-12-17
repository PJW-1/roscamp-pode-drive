"""scansim.py <판> <rel 시각...>: 그 시각 pode3 라이다 스캔을 참 세계에서 흉내 내고, scan_filter와 같은 규칙(AMCL 자세로 본 맵 좌표)으로 지운 뒤
장애물마다 원래 빔 수와 남은 빔 수, 몸(판정 다각형)에서 남은 점까지의 거리와 각 장애물까지의 참 거리를 적는다."""
import bisect, math, os, pickle, sys
from pathlib import Path
import numpy as np, yaml
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools/nav_bench")); sys.path.insert(0, str(REPO / "pode/pode_scan_filter"))
import metrics as mt, movers as mv
from pode_scan_filter.wall_band import WallBand, beam_points, parse_strips
run = sys.argv[1]; times = [float(v) for v in sys.argv[2:]]
D = pickle.load(open((CC + f"/{run}.pkl"), "rb")); S = pickle.load(open((CC + f"/{run}.st.pkl"), "rb"))
import gzip, re
log = gzip.open(REPO / f"results/2026-12-17/planner/orders/out/{run}/launch.log.gz", "rt", errors="ignore").read()
strips = parse_strips(re.search(r"\[pode3\.scan_filter\]: wall_band_m 0\.05, strips \[(.*)\]", log).group(1).replace("), (", ";").strip("()").replace(" ", ""))
my = yaml.safe_load((REPO / "sim/fleet_gz_sim/maps/arena_v7_fine.yaml").read_text())
raw = (REPO / "sim/fleet_gz_sim/maps" / my["image"]).read_bytes()
parts = re.match(rb"P5\s+(?:#[^\n]*\n)*\s*(\d+)\s+(\d+)\s+(\d+)\s", raw); W, Hh = int(parts[1]), int(parts[2])
img = np.frombuffer(raw[parts.end():], np.uint8).reshape(Hh, W)[::-1]
occ = (255 - img) / 255.0 > my["occupied_thresh"]
band = WallBand(occ, my["origin"][:2], my["resolution"], 0.05, strips)
print(f"strips {len(strips)}, map {W}x{Hh}, occupied {occ.sum()} cells")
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
def believed(r, t):
    st = S[(r, "sim/truth")]; k = min(range(len(st)), key=lambda i: abs(st[i][1] - t)); ts = st[k][0] + (t - st[k][1])
    am = [q for q in S[(r, "amcl_pose")] if q[0] <= ts]
    x, y, yaw = truth(r, t)
    if not am: return x, y, yaw
    s, _, ax, ay, ayaw = am[-1]; tx, ty, tyaw = interp(st, s, (2, 3, 4)); d = ayaw - tyaw; rx, ry = x - tx, y - ty
    return ax + math.cos(d)*rx - math.sin(d)*ry, ay + math.sin(d)*rx + math.cos(d)*ry, yaw + d
def lidar(p): return p[0] - 0.017*math.cos(p[2]), p[1] - 0.017*math.sin(p[2]), p[2] + math.pi
def ray_rect(ox, oy, dx, dy, poly):
    best = math.inf
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        ex, ey = x2 - x1, y2 - y1; den = dx*ey - dy*ex
        if abs(den) < 1e-12: continue
        s = ((x1-ox)*ey - (y1-oy)*ex)/den; u = ((x1-ox)*dy - (y1-oy)*dx)/den
        if s > 1e-6 and 0 <= u <= 1: best = min(best, s)
    return best
def ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox-cx, oy-cy; b = fx*dx + fy*dy; c = fx*fx + fy*fy - r*r; disc = b*b - c
    if disc < 0: return math.inf
    s = -b - math.sqrt(disc); return s if s > 1e-6 else math.inf
for rel in times:
    t = t0 + rel; me = truth("pode3", t); bel = believed("pode3", t); L = lidar(me); LB = lidar(bel)
    body = mv.to_world(BODY, *me)
    inc = math.tau / 640; hits = []
    for i in range(640):
        a = L[2] - math.pi + inc * i; dx, dy = math.cos(a), math.sin(a)
        r, who = math.inf, "none"
        for n, poly in OBS.items():
            d = ray_rect(L[0], L[1], dx, dy, poly)
            if d < r: r, who = d, n
        for o in ("pode1", "pode2"):
            p = lidar(truth(o, t)); d = ray_circle(L[0], L[1], dx, dy, p[0], p[1], 0.0278)
            if d < r: r, who = d, o + "_lidar"
        hits.append((r, who))
    ranges = np.array([r if 0.05 <= r <= 12 else np.inf for r, _ in hits])
    xs, ys = beam_points(ranges, -math.pi, inc, LB)
    fin = np.isfinite(ranges); drop = np.zeros(640, bool); drop[fin] = band.drops(xs[fin], ys[fin])
    print(f"== rel {rel:.2f}: truth ({me[0]:.3f},{me[1]:.3f},{math.degrees(me[2]):.1f}) believed ({bel[0]:.3f},{bel[1]:.3f},{math.degrees(bel[2]):.1f})")
    tx, ty = L[0] + ranges*np.cos(L[2] - math.pi + inc*np.arange(640)), L[1] + ranges*np.sin(L[2] - math.pi + inc*np.arange(640))
    for n in sorted(set(w for _, w in hits), key=lambda n: min(r for r, w in hits if w == n)):
        idx = [i for i in range(640) if hits[i][1] == n and fin[i]]
        if not idx: continue
        kept = [i for i in idx if not drop[i]]
        poly = OBS.get(n)
        td = mv.poly_dist(body, poly) if poly else None
        kd = min((mv.poly_dist([(tx[i], ty[i])], body) for i in kept), default=None)
        print(f"   {n:12s} beams {len(idx):3d} kept {len(kept):3d} | true body gap {'' if td is None else f'{td*1000:.1f} mm'} | nearest kept point to body {'-' if kd is None else f'{kd*1000:.1f} mm'}")
