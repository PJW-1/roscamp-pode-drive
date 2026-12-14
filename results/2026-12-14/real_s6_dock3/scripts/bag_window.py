# 로봇 bag에서 한 구간의 odom 자세 · cmd_vel을 0.5 s 간격으로 찍는다
# 사용: python3 bag_window.py <bag> <ns> <t0> <t1>   (t는 벽시계 초)
import math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
bag, ns, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("", ""))
r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ns}/odom", f"/{ns}/cmd_vel"]))
odom, cmd = [], []
while r.has_next():
    topic, data, t = r.read_next()
    t /= 1e9
    if t < t0 - 1 or t > t1 + 1:
        continue
    if topic.endswith("odom"):
        m = deserialize_message(data, Odometry); q = m.pose.pose.orientation
        odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y, math.degrees(2 * math.atan2(q.z, q.w))))
    else:
        m = deserialize_message(data, Twist); cmd.append((t, m.linear.x, m.angular.z))
def at(rows, t):
    best = None
    for row in rows:
        if row[0] <= t: best = row
        else: break
    return best
o0 = at(odom, t0)
t = t0
while t <= t1 + 0.01:
    o, c = at(odom, t), at(cmd, t)
    d = math.hypot(o[1] - o0[1], o[2] - o0[2]) if o and o0 else float("nan")
    print(f"{t - t0:5.1f} s  moved {d*100:5.1f} cm  yaw {o[3] - o0[3]:+6.1f} deg  cmd v {c[1] if c else 0:+.3f} w {c[2] if c else 0:+.3f}  (cmd age {t - c[0] if c else -1:.1f} s)")
    t += 0.5
