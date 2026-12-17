"""near7.py <판> [틈 문턱 m]: pode3 참 자세(약 50 Hz)마다 정적 물체 · 상자 · 다른 로봇과의 판정 다각형 틈을 재고,
문턱 아래 구간을 묶어 최소 틈, 자세, 명령, 그때 다리 종류(줄 · Nav2 다리)를 적는다. 끝에 다리 종류별 최소 틈."""
import bisect, csv, math, os, pickle, sys
from pathlib import Path
import yaml
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt, movers as mv
run = sys.argv[1]; NEAR = float(sys.argv[2]) if len(sys.argv) > 2 else 0.015
OUT = REPO / f"results/2026-12-17/planner/orders/out/{run}"
D = pickle.load(open((CC + f"/{run}.pkl"), "rb")); S = pickle.load(open((CC + f"/{run}.st.pkl"), "rb"))
BODY = mt.footprint(); names = ["wall_S", "wall_N", "wall_W", "wall_E", "shelf_A", "shelf_SW", "shelf_SE", "div_1", "div_2"]
OBS = dict(zip(names, mt.arena_rects()))
ob = yaml.safe_load((OUT / "obstacles.yaml").read_text()); lx, ly = ob["size_m"][:2]
for n, (x, y) in ob["boxes"].items(): OBS["box_" + n] = mv.rect(x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2)
CEN = {n: (sum(p[0] for p in r)/4, sum(p[1] for p in r)/4, max(math.dist((sum(p[0] for p in r)/4, sum(p[1] for p in r)/4), p) for p in r)) for n, r in OBS.items()}
st = S[("pode3", "sim/truth")]; recv = [r[1] for r in st]
t0 = D["truth"]["pode3"][0][0]
def simt(t): k = min(max(bisect.bisect_left(recv, t), 0), len(st)-1); return st[k][0] + (t - st[k][1])
legs = []
for r in csv.DictReader(open(OUT / "events.csv")):
    if r["source"] == "pode3" and r["code"] in ("CLEAN_SENT", "ORDER_SENT", "CLEAN_HOME"):
        d = r["detail"]; legs.append((float(r["time_s"]), "line" if d.startswith("line") else ("detour" if d.startswith("detour") else d.split(",")[0][:28])))
lt = [l[0] for l in legs]
def leg(s):
    i = bisect.bisect_right(lt, s) - 1; return legs[i] if i >= 0 else (0, "?")
others = {r: D["truth"][r] for r in ("pode1", "pode2")}; ot = {r: [p[0] for p in v] for r, v in others.items()}
cmd = D["cmd"]["pode3"]; ct = [c[0] for c in cmd]
events, cur, best = [], None, {}
for p in D["truth"]["pode3"]:
    t, x, y, yaw = p[0], p[1], p[2], p[3]
    body = None; lo = (9.9, "")
    for n, (cx, cy, rad) in CEN.items():
        if math.dist((x, y), (cx, cy)) > rad + 0.11: continue
        body = body or mv.to_world(BODY, x, y, yaw); d = mv.poly_dist(body, OBS[n])
        if d < lo[0]: lo = (d, n)
    for r, tr in others.items():
        k = min(max(bisect.bisect_left(ot[r], t), 0), len(tr)-1); q = tr[k]
        if math.dist((x, y), (q[1], q[2])) > 0.22: continue
        body = body or mv.to_world(BODY, x, y, yaw); d = mv.poly_dist(body, mv.to_world(BODY, q[1], q[2], q[3]))
        if d < lo[0]: lo = (d, r)
    if lo[0] > 9: continue
    s = simt(t); L = leg(s)[1]; kind = "line" if L == "line" else "nav2:" + L
    key = (kind, lo[1])
    if key not in best or lo[0] < best[key][0]: best[key] = (lo[0], s, x, y, math.degrees(yaw))
    if lo[0] < NEAR:
        if cur and cur["who"] == lo[1] and t - cur["t1"] < 1.0:
            cur["t1"] = t
            if lo[0] < cur["d"]: cur.update(d=lo[0], at=(x, y, yaw), s=s, kind=kind)
        else:
            cur = dict(who=lo[1], t0=t, t1=t, d=lo[0], at=(x, y, yaw), s=s, kind=kind); events.append(cur)
print(f"##### {run}: {len(events)} near events (< {NEAR*1000:.0f} mm)")
for e in events:
    c = cmd[max(0, bisect.bisect_right(ct, e["t0"]) - 1)]
    cs = [q for q in cmd if e["t0"] <= q[0] <= e["t1"]]
    v = sum(q[1] for q in cs)/len(cs) if cs else c[1]; w = sum(abs(q[2]) for q in cs)/len(cs) if cs else abs(c[2])
    print(f"  sim {e['s']:7.2f} {e['t1']-e['t0']:5.2f} s {e['who']:11s} {e['d']*1000:5.1f} mm at ({e['at'][0]:.3f},{e['at'][1]:.3f}) yaw {math.degrees(e['at'][2]):6.1f} mean v {v:+.3f} |w| {w:.2f} leg {e['kind']}")
print("  best per leg kind:")
for (k, n), (d, s, x, y, yaw) in sorted(best.items(), key=lambda z: z[1][0])[:12]:
    print(f"    {k:24s} {n:11s} {d*1000:6.1f} mm sim {s:7.2f} ({x:.3f},{y:.3f}) yaw {yaw:.0f}")
