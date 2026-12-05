"""TT-73 판 기록의 plans: 시각마다 경로가 사람 (1.139, 0.58) 옆을 얼마나 떨어져 지나는지(손 확인용)."""
import json, math, sys
from pathlib import Path
rec = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
t0 = rec["t_start"]
pl = rec["plans"]
print("plans", len(pl), "first item type", type(pl[0]).__name__, str(pl[0])[:200])
for p in pl:
    t, pts = p[0], p[1] if len(p) > 1 else []
    if not pts:
        continue
    near = min(pts, key=lambda q: math.dist(q[:2], (1.139, 0.58)))
    print(f"{t - t0:6.2f} n {len(pts)} closest to person {math.dist(near[:2], (1.139, 0.58)):.3f} at ({near[0]:.3f},{near[1]:.3f})")
