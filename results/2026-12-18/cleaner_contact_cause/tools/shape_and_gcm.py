import bisect, math, os, pickle, sys
from pathlib import Path
CC = os.path.expanduser(os.environ.get("CC_DIR", "~/cc1218"))  # load*.py가 만든 pickle 폴더
REPO = Path(__file__).resolve().parents[4]; sys.path.insert(0, str(REPO / "tools/nav_bench"))
import metrics as mt, movers as mv
from outline import H as GZ
BODY = mt.footprint()
print("judge polygon vertex -> signed distance to Gazebo outline (+ = polygon outside the body), mm")
def sd(p, poly):
    d = min(mv.poly_dist([p], [a, b]) for a, b in zip(poly, poly[1:] + poly[:1])); return -d if mv._inside(p, poly) else d
for v in BODY: print(f"   ({v[0]*1000:6.1f},{v[1]*1000:6.1f}) {sd(v, GZ)*1000:+.1f}")
out = [(sd(h, BODY)*1000, h) for h in GZ]; print("Gazebo outline points outside the judge polygon:", [(round(d, 1), round(h[0]*1000, 1), round(h[1]*1000, 1)) for d, h in out if d > 0.05])
D = pickle.load(open((CC + "/lattice_2.pkl"), "rb")); t0 = D["truth"]["pode3"][0][0]
for g in D["gcm"]["pode3"]:
    if 485.0 <= g[0]-t0 <= 486.9:
        _, res, w, h, ox, oy, data = g
        def cell(x, y): return data[int((y-oy)/res)*w + int((x-ox)/res)]
        print(f"gcm {g[0]-t0:.2f}: start (0.75,0.24) {cell(0.75,0.24)}, (0.748,0.255) {cell(0.748,0.255)}, west (0.70,0.24) {cell(0.70,0.24)}, (0.65,0.22) {cell(0.65,0.22)}, (0.60,0.20) {cell(0.60,0.20)}; row y=0.24 x 0.60..0.82:", [cell(0.60+0.02*i, 0.24) for i in range(12)])
