"""구석 북쪽(남쪽 진열대 동쪽 끝과 W 사이) 길: 지도 장애물 · keepout, 청소 격자에서 열린 칸."""
import sys, math
from dataclasses import replace
sys.path.insert(0, "test")
from fleet_core.common.params import load_params
from test_zone_cleaning import CLEANER_NAME, World
w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=replace(load_params(), clean_conflict="predict"))
w.step()
site, plan, t = w.site, w.t._clean_plan, w.t
print("zones", {z: getattr(site.zones[z], "rects", None) for z in ("WORK_DOCK", "HALL")})
for attr in ("shelves", "obstacles", "walls", "boxes"):
    if hasattr(site, attr):
        print(attr, getattr(site, attr))
g = plan.grid
xs = [i for i, x in enumerate(g.xs) if 1.45 <= x <= 1.97]
ys = [j for j, y in enumerate(g.ys) if 0.10 <= y <= 0.66]
print("     " + "".join(f"{g.xs[i]:.2f}"[-3:-1] for i in xs))
steps = plan.steps((1.6625, 0.2875))
for j in reversed(ys):
    row = ""
    for i in xs:
        row += ("##" if not plan.free[j, i] else (" ." if math.isfinite(steps[j, i]) else " x"))
    print(f"{g.ys[j]:.3f} {row}")
