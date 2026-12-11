"""3판 pode3 참 자세: 349 ~ 352 s, P-1 · E-1까지 거리(끝 판정 laps.py의 0.15 · 0.05와 비교)."""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path.home() / "gg_build/s1211/g4/src/results/2026-12-02/cleaner_v7_stuck/gz"))
import analyze_gz as gz
P1, E1 = gz.SITE.node_pose("P-1")[:2], gz.SITE.node_pose("E-1")[:2]
print("P-1", P1, "E-1", E1)
tr = gz.truth(Path.home() / "gz_runs/s1212h4/h4/3_on/bag")
for t, x, y, yaw in tr["pode3"]:
    if 349.0 <= t <= 352.0:
        dp, de = math.dist((x, y), P1), math.dist((x, y), E1)
        print(f"{t:.2f} ({x:.4f}, {y:.4f}) P-1 {dp:.3f} E-1 {de:.3f} old_rule_parked={dp <= 0.15} new_rule_parked={dp <= 0.15 and de > 0.05}")
