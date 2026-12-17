"""mesh_depth.py: lattice_2 접촉 동안 base_link 충돌 STL의 실제 꼭짓점(높이 포함) 가운데 진열대 상자(0 ~ 0.15 m) 안에 든 것을 센다.
껍질이 아니라 몸 표면의 점이므로, 하나라도 들면 3차원 겹침이다."""
import bisect, math, os, pickle, sys
from pathlib import Path
import numpy as np
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))
REPO = Path(__file__).resolve().parents[4]; sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt
from outline import STL, vertices
V = vertices(os.path.join(STL, "base_link.stl")); V = V[np.abs(V[:, 0]) < 0.2]
z = V[:, 2] + 0.028
x0, y0 = mt.arena_rects()[5][0]; x1, y1 = mt.arena_rects()[5][2]
D = pickle.load(open(CC + "/lattice_2.pkl", "rb")); tr = D["truth"]["pode3"]; t0 = tr[0][0]
best = (0, None); hit = []
for p in tr:
    if not 487.3 <= p[0] - t0 <= 488.8: continue
    c, s = math.cos(p[3]), math.sin(p[3]); X = p[1] + c * V[:, 0] - s * V[:, 1]; Y = p[2] + s * V[:, 0] + c * V[:, 1]
    m = (X > x0) & (X < x1) & (Y > y0) & (Y < y1) & (z > 0) & (z < 0.15)
    if not m.any(): continue
    d = np.minimum.reduce([X[m] - x0, x1 - X[m], Y[m] - y0, y1 - Y[m]]); hit.append(p[0] - t0); i = d.argmax()
    if d[i] > best[0]: best = (d[i], (p[0] - t0, m.sum(), tuple(np.round(V[m][i] * 1000, 1)), round(z[m][i] * 1000, 1)))
print(f"shelf_SW x {x0}..{x1} y {y0}..{y1}; base_link vertices {len(V)}")
print(f"samples with vertices inside: {len(hit)}, t {hit[0]:.2f}..{hit[-1]:.2f}" if hit else "no vertex inside")
print(f"deepest {best[0]*1000:.2f} mm: t, count, vertex mm (base_link frame), height mm =", best[1])
