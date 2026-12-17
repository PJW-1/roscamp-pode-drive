"""판 pickle에서 청소 로봇(pode3)의 접촉 · 가까움 순간을 찾고, 순간마다 자세 · 움직임 · 명령 · 깊이 · AMCL 차이를 찍는다.
contacts.py <pickle> <판 폴더> <저장소> [가까움 m=0.01]"""
import bisect, math, pickle, sys
from pathlib import Path
import yaml
D = pickle.load(open(sys.argv[1], "rb"))
run, repo = Path(sys.argv[2]), Path(sys.argv[3])
near = float(sys.argv[4]) if len(sys.argv) > 4 else 0.01
sys.path.insert(0, str(repo / "tools/nav_bench"))
import metrics as mt, movers as mv
BODY = mt.footprint()
statics = mt.arena_rects()
names = ["wall_S", "wall_N", "wall_W", "wall_E", "shelf_A", "shelf_SW", "shelf_SE", "div_1", "div_2"]
ob = yaml.safe_load((run / "obstacles.yaml").read_text()); lx, ly = ob["size_m"][:2]
rects = list(zip(names, statics)) + [(n, mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2)) for n, (x, y) in ob["boxes"].items()]

def interp(track, t):
    k = bisect.bisect_left([p[0] for p in track], t)
    k = min(max(k, 1), len(track) - 1)
    a, b = track[k - 1], track[k]
    u = 0.0 if b[0] == a[0] else max(0.0, min(1.0, (t - a[0]) / (b[0] - a[0])))
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * math.remainder(b[3] - a[3], math.tau))

def sat_depth(p, q):
    """두 볼록 다각형의 겹친 깊이(분리축 최소 겹침, m). 떨어져 있으면 음수."""
    best = math.inf
    for poly in (p, q):
        for a, b in zip(poly, poly[1:] + poly[:1]):
            nx, ny = b[1] - a[1], a[0] - b[0]; n = math.hypot(nx, ny); nx, ny = nx / n, ny / n
            pp = [x * nx + y * ny for x, y in p]; qq = [x * nx + y * ny for x, y in q]
            best = min(best, min(max(pp), max(qq)) - max(min(pp), min(qq)))
    return best

def body_part(px, py):
    if px <= -0.06: return "rear" + (" corner L" if py > 0.03 else " corner R" if py < -0.03 else "")
    if px >= 0.03: return "front"
    return "side L" if py > 0 else "side R"

def touch_points(world, obst, x, y, yaw):
    """닿은 자리를 몸 틀로: 장애물 안에 든 몸 꼭짓점, 몸 안에 든 장애물 꼭짓점."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for (wx, wy), (bx, by) in zip(world, BODY):
        if mv._inside((wx, wy), obst):
            out.append(f"body vertex ({bx:+.3f},{by:+.3f}) {body_part(bx, by)}")
    for wx, wy in obst:
        if mv._inside((wx, wy), world):
            dx, dy = wx - x, wy - y; bx, by = c * dx + s * dy, -s * dx + c * dy
            out.append(f"obstacle corner in body at ({bx:+.3f},{by:+.3f}) {body_part(bx, by)}")
    if not out:  # 변끼리 스침: 가장 가까운 몸 꼭짓점
        d, bx, by = min((min(mv._seg_dist(w, a, b) for a, b in zip(obst, obst[1:] + obst[:1])), bx, by) for w, (bx, by) in zip(world, BODY))
        out.append(f"edge graze near body vertex ({bx:+.3f},{by:+.3f}) {body_part(bx, by)}")
    return out

tr = D["truth"]["pode3"]
t0 = tr[0][0]
# 20 ms로 이은 자세(판정기와 같게) + 기록 자세
ts = sorted(set([p[0] for p in tr] + [n * 0.02 for n in range(math.ceil(tr[0][0] / 0.02), math.floor(tr[-1][0] / 0.02) + 1)]))
others = {r: D["truth"][r] for r in D["truth"] if r != "pode3"}
hits = []
for t in ts:
    x, y, yaw = interp(tr, t)
    w = mv.to_world(BODY, x, y, yaw)
    cands = [(n, r) for n, r in rects]
    for r, otr in others.items():
        ox, oy, oyaw = interp(otr, t)
        if math.dist((x, y), (ox, oy)) < 0.3:
            cands.append((r, mv.to_world(BODY, ox, oy, oyaw)))
    for n, r in cands:
        if math.dist((x, y), (sum(p[0] for p in r) / len(r), sum(p[1] for p in r) / len(r))) > 1.2 and n.startswith(("wall", "shelf_A")) is False:
            pass
        d = mv.poly_dist(w, r)
        if d <= near:
            hits.append((t, n, d, x, y, yaw, sat_depth(w, r) if d <= 0 else -d, w, r))
# 묶기: 같은 상대, 0.5 s 안
groups = []
for h in hits:
    if groups and groups[-1][-1][1] == h[1] and h[0] - groups[-1][-1][0] < 0.5:
        groups[-1].append(h)
    else:
        groups.append([h])
def near_rows(rows, t, k=1):
    i = bisect.bisect_left([r[0] for r in rows], t)
    return rows[max(0, i - k):i + k]
for g in groups:
    if min(h[2] for h in g) > 0 and min(h[2] for h in g) > near:
        continue
    deep = max(g, key=lambda h: h[6])
    t, n, d, x, y, yaw, depth, w, r = deep
    touching = [h for h in g if h[2] <= 0]
    print(f"== {n}: t {g[0][0]-t0:.2f}..{g[-1][0]-t0:.2f} s (contact {len(touching)} samples"
          + (f", {touching[0][0]-t0:.2f}..{touching[-1][0]-t0:.2f}" if touching else "") + f"), min gap {min(h[2] for h in g)*1000:.1f} mm, max depth {max(0, depth)*1000:.1f} mm")
    print(f"   deepest at {t-t0:.2f}: truth ({x:.4f},{y:.4f}) yaw {math.degrees(yaw):.1f}")
    if depth > 0:
        for s in touch_points(w, r, x, y, yaw): print("   ", s)
    # 움직임: 참 자세 twist, 명령
    tw = near_rows(tr, t, 1)
    for row in tw: print(f"   truth twist t {row[0]-t0:.2f} v {row[4]:+.3f} w {row[5]:+.3f}")
    for row in near_rows(D["cmd"]["pode3"], t, 3): print(f"   cmd_vel t {row[0]-t0:.2f} v {row[1]:+.3f} w {row[2]:+.3f}")
    am = near_rows(D["amcl"]["pode3"], t, 1)
    for row in am:
        tx, ty, tyaw = interp(tr, row[0])
        print(f"   amcl t {row[0]-t0:.2f} ({row[1]:.4f},{row[2]:.4f}) yaw {math.degrees(row[3]):.1f}  truth-at-same-t ({tx:.4f},{ty:.4f}) yaw {math.degrees(tyaw):.1f}  d ({row[1]-tx:+.4f},{row[2]-ty:+.4f}) dyaw {math.degrees(math.remainder(row[3]-tyaw, math.tau)):+.1f}")
print("t0 (first truth, wall clock):", f"{t0:.3f}")
