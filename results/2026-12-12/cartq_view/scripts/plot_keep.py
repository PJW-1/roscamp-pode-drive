"""line 7 두 번째 시도(바퀴 끝 재시도) 때: 첫 시도의 마지막 plan(길 유지 노드가 지켜 둔 길로 보임) · 두 번째 시도의 새 plan ·
참 궤적 · 진열대를 한 그림에 그린다. 지켜 둔 길의 남은 부분(로봇에 가장 가까운 꼭짓점부터) 길이도 셈한다(읽기만)."""
import math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, Path
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon
run, out, t_retry = sys.argv[1], sys.argv[2], float(sys.argv[3])
GOAL = (1.663, 0.537)
SHELVES = [[0.654, 0.754, 1.574, 0.794], [0.704, 0.364, 1.014, 0.404], [1.264, 0.364, 1.574, 0.404], [0.24, 0.0, 0.26, 0.1], [0.5, 0.0, 0.52, 0.1]]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=run + "/bag"), rosbag2_py.ConverterOptions("", ""))
plans, truth = [], []
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == "/pode3/plan":
        m = deserialize_message(data, Path)
        p = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
        if p and math.dist(p[-1], GOAL) < 0.02:
            plans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p))
    elif topic == "/pode3/sim/truth":
        m = deserialize_message(data, Odometry); q = m.pose.pose.orientation
        truth.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                      math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)))
first = [p for p in plans if p[0] < t_retry]
second = [p for p in plans if p[0] >= t_retry]
kept = first[-1][1]
robot = min(truth, key=lambda s: abs(s[0] - t_retry))
k = min(range(len(kept)), key=lambda i: math.dist(kept[i], robot[1:3]))
rest = kept[k:]
L = lambda p: sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1))
print(f"plans to line 7 start: first attempt {[round(t, 2) for t, _ in first]}, second {[round(t, 2) for t, _ in second]}")
print(f"robot at retry t={robot[0]:.2f}: ({robot[1]:.3f},{robot[2]:.3f}); last first-attempt plan stamp {first[-1][0]:.2f}, "
      f"rest from vertex {k} ({rest[0][0]:.3f},{rest[0][1]:.3f}) length {L(rest):.2f} m, gap robot->rest {math.dist(rest[0], robot[1:3]):.3f} m; "
      f"new plan length {L(second[0][1]):.2f} m")
fig, ax = plt.subplots(figsize=(11, 6))
for x0, y0, x1, y1 in SHELVES:
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="0.35"))
ax.plot(*zip(*kept), "-", color="orange", lw=1.5, label=f"first-attempt plan t={first[-1][0]:.1f}s (kept route)")
ax.plot(*zip(*rest), "-", color="red", lw=3, label=f"kept rest {L(rest):.2f} m (what plan_keep returned)")
ax.plot(*zip(*second[0][1]), "--", color="blue", lw=1.5, label=f"new plan t={second[0][0]:.1f}s {L(second[0][1]):.2f} m (dropped)")
seg = [s for s in truth if t_retry - 0.5 <= s[0] <= t_retry + 6]
ax.plot([s[1] for s in seg], [s[2] for s in seg], "g-", lw=2, label="true path (retry .. +6 s)")
ax.plot([robot[1], rest[0][0]], [robot[2], rest[0][1]], "k:", lw=1.5, label="straight join robot -> kept rest")
ax.plot(*GOAL, "b*", ms=14)
hit = min(seg, key=lambda s: abs(s[0] - (t_retry + 2.6)))
for s in (robot, hit):
    c, sn = math.cos(s[3]), math.sin(s[3])
    pts = [(-0.018 + a * 0.06, b * 0.056) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    ax.add_patch(Polygon([(s[1] + c * x - sn * y, s[2] + sn * x + c * y) for x, y in pts], fill=False, ec="green"))
ax.set_xlim(0.95, 1.85); ax.set_ylim(0.15, 0.72); ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(fontsize=8, loc="upper left")
ax.set_title(f"{run.split('/')[-2]}: line 7 lap-end retry, plan_keep kept the old route")
plt.tight_layout(); plt.savefig(out, dpi=120)
