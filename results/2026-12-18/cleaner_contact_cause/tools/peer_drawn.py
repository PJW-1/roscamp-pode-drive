"""peer_drawn.py: pode3의 전역 코스트맵(bag 기록)에 P-3에 선 로봇이 실제로 어디에 찍혔는지 읽는다.
P-3 둘레의 막힌 칸(100)에 '발자국 + 2 mm' 그림을 5 mm · 2° 간격으로 맞춰 가장 잘 겹치는 자리를 찾고(칸 1 cm),
참 자리와 gapview.py가 다시 계산한 자리(AMCL 보정 + 참 이동)를 나란히 적는다."""
import bisect, math, os, pickle, sys
from pathlib import Path
import numpy as np
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))
REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "pode/pode_peer_obstacles"))
from pode_peer_obstacles.body import footprint_points, CENTRE_M
CASES = [("lattice_3", "pode1", 422.4), ("smac4_1", "pode1", 391.43), ("navfn_1", "pode2", 354.2), ("smac4_2", "pode2", 348.01), ("lattice_2", "pode1", 481.93)]
def interp(tr, t, kt, ks):
    ts = [r[kt] for r in tr]; i = min(max(bisect.bisect_left(ts, t), 1), len(tr) - 1); a, b = tr[i-1], tr[i]
    u = 0.0 if b[kt] == a[kt] else max(0., min(1., (t - a[kt]) / (b[kt] - a[kt])))
    return a[ks[0]] + u*(b[ks[0]]-a[ks[0]]), a[ks[1]] + u*(b[ks[1]]-a[ks[1]]), a[ks[2]] + u*math.remainder(b[ks[2]]-a[ks[2]], math.tau)
X0, X1, Y0, Y1 = 0.54, 0.73, 0.01, 0.22  # P-3 둘레(칸막이 · 남쪽 벽 밖)
for run, o, s in CASES:
    D = pickle.load(open(f"{CC}/{run}.pkl", "rb")); S = pickle.load(open(f"{CC}/{run}.st.pkl", "rb"))
    st = S[("pode3", "sim/truth")]; k = min(range(len(st)), key=lambda i: abs(st[i][0] - s)); recv = st[k][1]
    g = [c for c in D["gcm"]["pode3"] if c[0] <= recv][-1]; t, res, w, h, ox, oy, data = g
    grid = np.frombuffer(bytes(data), np.uint8).reshape(h, w) if not isinstance(data, np.ndarray) else data.reshape(h, w).astype(np.uint8)
    i0, i1 = round((X0-ox)/res), round((X1-ox)/res); j0, j1 = round((Y0-oy)/res), round((Y1-oy)/res)
    seen = grid[j0:j1, i0:i1] == 100
    so = S[(o, "sim/truth")]; ko = min(range(len(so)), key=lambda i: abs(so[i][1] - t)); tsim = so[ko][0]
    tx, ty, tyaw = interp(so, tsim, 0, (2, 3, 4))
    am = [q for q in S[(o, "amcl_pose")] if q[0] <= tsim][-1]; ax, ay, ayaw = interp(so, am[0], 0, (2, 3, 4)); d = am[4]-ayaw
    bx = am[2] + math.cos(d)*(tx-ax) - math.sin(d)*(ty-ay); by = am[3] + math.sin(d)*(tx-ax) + math.cos(d)*(ty-ay)
    best = (-1, None)
    for dx in np.arange(-0.04, 0.0401, 0.0025):
        for dy in np.arange(-0.04, 0.0401, 0.0025):
            for dq in (-4, -2, 0, 2):
                m = np.zeros_like(seen)
                for px, py in footprint_points(tx+dx, ty+dy, tyaw+math.radians(dq), 0.005, centre_m=CENTRE_M):
                    i, j = int((px-ox)/res)-i0, int((py-oy)/res)-j0
                    if 0 <= i < i1-i0 and 0 <= j < j1-j0: m[j, i] = True
                iou = (m & seen).sum() / max(1, (m | seen).sum())
                if iou > best[0]: best = (iou, [(dx, dy, dq)])
                elif iou == best[0]: best[1].append((dx, dy, dq))
    mx, my = np.mean([b[0] for b in best[1]]), np.mean([b[1] for b in best[1]])
    print(f"{run} sim {s}: {o} cells {seen.sum()}, costmap {recv-t:.2f} s old | drawn - truth ({mx*100:+.1f},{my*100:+.1f}) cm (IoU {best[0]:.2f}, {len(best[1])} ties) | recomputed - truth ({(bx-tx)*100:+.1f},{(by-ty)*100:+.1f}) cm")
