# 판 bag의 /pode3/sim/truth로 몸(coverage.FOOTPRINT)의 가장 동쪽 x를 구해 동쪽 벽 x=1.98과 견준다(시간 창 안 가장 깊은 자리)
import sys, math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
FP = ((0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
      (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042),
      (-0.049, -0.049), (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021))
WALL_X = 1.98
run, t_from, t_to = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/pode3/sim/truth"]))
best = None
n = 0
while r.has_next():
    topic, data, _ = r.read_next()
    m = deserialize_message(data, get_message(types[topic]))
    s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if not (t_from <= s <= t_to):
        continue
    p, q = m.pose.pose.position, m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    c, si = math.cos(yaw), math.sin(yaw)
    xs = [(p.x + c * a - si * b, a, b) for a, b in FP]
    mx = max(xs)
    n += 1
    if mx[0] > WALL_X - 0.01:
        print("t %.2f truth (%.4f, %.4f) yaw %.1f deg east body x %.4f (corner %s) depth %.4f" % (
            s, p.x, p.y, math.degrees(yaw), mx[0], (mx[1], mx[2]), mx[0] - WALL_X))
    if best is None or mx[0] > best[0]:
        best = (mx[0], s, p.x, p.y, math.degrees(yaw), (mx[1], mx[2]))
print("samples", n, "deepest: east x %.4f at t %.2f truth (%.4f, %.4f) yaw %.1f corner %s, depth %.4f m" % (
    best[0], best[1], best[2], best[3], best[4], best[5], best[0] - WALL_X))
