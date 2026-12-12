"""닿은 순간 앞뒤(sim t0-3 ~ t0+3 s)에 cmd_vel · 참 자세 · 회전 안전 옮기기 경로 · Nav2 plan을 시각 순으로 적는다(읽기만)."""
import math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
run, t0 = sys.argv[1], float(sys.argv[2])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=run + "/bag"), rosbag2_py.ConverterOptions("", ""))
rows, tmap = [], []
while r.has_next():
    topic, data, trec = r.read_next()
    if topic == "/pode3/sim/truth":
        m = deserialize_message(data, Odometry); q = m.pose.pose.orientation
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        tmap.append((trec * 1e-9, ts))
        rows.append((trec * 1e-9, "truth", f"({m.pose.pose.position.x:.3f},{m.pose.pose.position.y:.3f}) yaw {math.degrees(math.atan2(2*q.w*q.z, 1-2*q.z*q.z)):.1f}"))
    elif topic == "/pode3/cmd_vel":
        m = deserialize_message(data, Twist); rows.append((trec * 1e-9, "cmd", f"vx {m.linear.x:+.3f} wz {m.angular.z:+.3f}"))
    elif topic in ("/pode3/rotate_guard/path", "/pode3/plan"):
        m = deserialize_message(data, Path); p = m.poses
        rows.append((trec * 1e-9, topic.split("/")[-2] if "guard" in topic else "plan",
                     f"n={len(p)} {('(%.3f,%.3f)->(%.3f,%.3f)' % (p[0].pose.position.x, p[0].pose.position.y, p[-1].pose.position.x, p[-1].pose.position.y)) if p else ''}"))
a = np.array(tmap)
def sim(tr):
    k = int(np.clip(np.searchsorted(a[:, 0], tr), 1, len(a) - 1))
    (r0, s0), (r1, s1) = a[k - 1], a[k]
    return s0 + (tr - r0) * (s1 - s0) / max(r1 - r0, 1e-9)
last = {}
for tr, k, txt in sorted(rows):
    ts = sim(tr)
    if t0 - 3 <= ts <= t0 + 3:
        if k == "truth":
            if ts - last.get(k, -9) < 0.25: continue
        if k == "cmd":
            if ts - last.get(k, -9) < 0.25: continue
        last[k] = ts
        print(f"{ts:7.2f} {k:6s} {txt}")
