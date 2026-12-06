# Codex 지적 확인: stage0_3에서 214 ~ 900 s 동안 세 로봇이 정말 멈춰 있었나(참 자세 표본 전부), stage0_2에서 pode3가 217.3 ~ 252 s 동안 멈춰 있었나
import sys, math
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz/results/2026-12-06/cleaner_yield_gz/scripts")
import yield_metrics as ym
from pathlib import Path
R = Path("/home/pjw/gz_runs/cleaner_yield_gz")
def truth_of(run):
    bag = ym.read_bag(R / run / "bag", [f"/{r}/sim/truth" for r in ym.ROBOTS])
    return {r: [(ym._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, ym._yaw(m.pose.pose.orientation))
                for _, m in bag[f"/{r}/sim/truth"]] for r in ym.ROBOTS}
def still(seq, t0, t1):
    s = [p for p in seq if t0 <= p[0] <= t1]
    if not s: return "no samples"
    x0, y0, a0 = s[0][1], s[0][2], s[0][3]
    dmax = max(math.hypot(x - x0, y - y0) for _, x, y, _ in s)
    amax = max(abs(math.atan2(math.sin(a - a0), math.cos(a - a0))) for *_, a in s)
    gap = max(b[0] - a[0] for a, b in zip(s, s[1:])) if len(s) > 1 else None
    return f"samples {len(s)} ({s[0][0]:.1f}..{s[-1][0]:.1f} s, largest gap {gap:.2f} s), max move {dmax*1000:.1f} mm, max turn {math.degrees(amax):.2f} deg"
t3 = truth_of("fleet8_stage0_3")
for r in ym.ROBOTS: print("stage0_3", r, "214-900:", still(t3[r], 214.2, 900))
t2 = truth_of("fleet8_stage0_2")
print("stage0_2 pode3 217.3-252:", still(t2["pode3"], 217.3, 252))
print("stage0_2 pode3 217.3-258.5:", still(t2["pode3"], 217.3, 258.5))
