#!/usr/bin/env python3
"""kbag.py <판> <로봇> <t0> <t1> <goal_x> <goal_y> <goal_yaw_deg> [step]: W 앞 회전 분석.
시각마다 참 자리 · 방향, AMCL 자리 · 방향, 명령(v, w), 목표까지 거리(참 · AMCL), 목표 쪽 방향과 몸 방향의 차(AMCL),
끝 방향과의 차를 적는다. 끝에 누적 회전각(참)과 cmd w의 부호가 바뀐 때를 적는다."""
import math, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, robot = sys.argv[1], sys.argv[2]
t0, t1, gx, gy, gyaw = (float(v) for v in sys.argv[3:8]); gyaw = math.radians(gyaw)
step = float(sys.argv[8]) if len(sys.argv) > 8 else 0.2
folder = Path.home() / "gz_runs/real1217_1218" / run
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
reader.set_filter(rb.StorageFilter(topics=[f"/{robot}/sim/truth", f"/{robot}/amcl_pose", f"/{robot}/cmd_vel"]))
tr, am, cm, clock = [], [], [], []
yawq = lambda q: 2 * math.atan2(q.z, q.w)
while reader.has_next():
    topic, raw, ns = reader.read_next()
    m = deserialize_message(raw, types[topic])
    if topic.endswith("truth"):
        s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
        tr.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yawq(m.pose.pose.orientation))); clock.append((ns, t))
    elif topic.endswith("amcl_pose"):
        s = m.header.stamp; am.append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yawq(m.pose.pose.orientation)))
    else:
        cm.append((ns, m.linear.x, m.angular.z))
keys = [c[0] for c in clock]
cm = [(clock[max(0, bisect_right(keys, ns) - 1)][1], v, w) for ns, v, w in cm]
def last(rows, t):
    i = bisect_right([r[0] for r in rows], t) - 1; return rows[i] if i >= 0 else None
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
print(f"{run} {robot} goal ({gx},{gy},{math.degrees(gyaw):.0f})")
print(" t     truth(x,y,yaw)        amcl(x,y,yaw) [age]        v      w     d_truth d_amcl  bearing-yaw(amcl) yaw-goal(amcl)")
t = t0
while t <= t1:
    a, b, c = last(tr, t), last(am, t), last(cm, t)
    db = math.hypot(gx - b[1], gy - b[2]) if b else float("nan")
    brg = math.degrees(wrap(math.atan2(gy - b[2], gx - b[1]) - b[3])) if b else float("nan")
    print(f"{t:5.1f} ({a[1]:.3f},{a[2]:.3f},{math.degrees(a[3]):5.0f}) ({b[1]:.3f},{b[2]:.3f},{math.degrees(b[3]):5.0f})[{t-b[0]:.1f}] {c[1]:+.3f} {c[2]:+.3f} "
          f"{math.hypot(gx-a[1], gy-a[2]):.4f} {db:.4f} {brg:6.0f} {math.degrees(wrap(b[3]-gyaw)):6.0f}")
    t += step
seg = [r for r in tr if t0 <= r[0] <= t1]
tot = sum(abs(wrap(q[3] - p[3])) for p, q in zip(seg, seg[1:]))
print(f"total |turn| (truth) {math.degrees(tot):.0f} deg; truth base moved {math.hypot(seg[-1][1]-seg[0][1], seg[-1][2]-seg[0][2])*100:.1f} cm")
sgn, prev = None, None
for t, v, w in cm:
    if t0 <= t <= t1 and abs(w) > 0.05:
        s = w > 0
        if s != sgn: print(f"  w sign {'+' if s else '-'} from {t:.2f} (v {v:+.3f} w {w:+.3f})"); sgn = s
amw = [r for r in am if t0 <= r[0] <= t1]
print("amcl updates in window:", " ".join(f"{r[0]:.1f}:({r[1]:.3f},{r[2]:.3f},{math.degrees(r[3]):.0f})" for r in amw))
