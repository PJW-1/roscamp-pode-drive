"""청소 격자 빈칸과 상자 둘레(0.092 m) 막힘을 글자로 그린다: grid.py <저장소> <fleet_record.jsonl> <상자 cx> <cy> <x0> <x1> <y0> <y1>"""
import json, math, sys
sys.path.insert(0, sys.argv[1] + "/pc/fleet_core")
from fleet_core.traffic.site import site_from_text
from fleet_core.traffic.zone.cleaning import CleanPlan
head = json.loads(open(sys.argv[2]).readline())
site = site_from_text(head["map"])
plan = CleanPlan(site)
cx, cy, x0, x1, y0, y1 = map(float, sys.argv[3:9])
bx = (cx - 0.07, cy - 0.045, cx + 0.07, cy + 0.045)
def rect_d(p):
    dx = max(bx[0] - p[0], 0, p[0] - bx[2]); dy = max(bx[1] - p[1], 0, p[1] - bx[3]); return math.hypot(dx, dy)
g = plan.grid
print("res", g.res, "free", int(plan.free.sum()))
for j in range(g.h - 1, -1, -1):
    y = g.ys[j]
    if not (y0 <= y <= y1): continue
    row = ""
    for i in range(g.w):
        x = g.xs[i]
        if not (x0 <= x <= x1): continue
        c = "#" if rect_d((x, y)) == 0 else ("." if plan.free[j, i] else " ")
        if c == "." and rect_d((x, y)) <= 0.092: c = "x"
        row += c
    print(f"{y:.3f} {row}")
print("nodes", {n: tuple(round(v, 3) for v in site.node_pose(n)) for n in site.nodes if site.node_pose(n)[0] < 0.75 and site.node_pose(n)[1] < 0.75})
