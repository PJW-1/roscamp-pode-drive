# 판 bag에서 /pode3/amcl_pose와 /pode3/sim/truth를 같은 시각으로 맞춰 x · y 어긋남을 본다(가장자리 다리 2 끝 둘레)
import sys, math, bisect
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, t_from, t_to = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/pode3/amcl_pose", "/pode3/sim/truth"]))
amcl, truth = [], []
def stamp(m):
    h = getattr(m, "header", None)
    return None if h is None else h.stamp.sec + h.stamp.nanosec * 1e-9
while r.has_next():
    topic, data, t = r.read_next()
    m = deserialize_message(data, get_message(types[topic]))
    s = stamp(m)
    if topic == "/pode3/amcl_pose":
        p = m.pose.pose
        amcl.append((s, p.position.x, p.position.y))
    else:
        p = m.pose.pose if hasattr(m.pose, "pose") else m.pose
        truth.append((s, p.position.x, p.position.y))
print("types", types["/pode3/sim/truth"], "n amcl", len(amcl), "n truth", len(truth))
ts = [x[0] for x in truth]
rows = []
for s, x, y in amcl:
    if s is None or not (t_from <= s <= t_to):
        continue
    i = bisect.bisect_left(ts, s)
    if i >= len(ts):
        continue
    _, tx, ty = truth[i]
    rows.append((s, x, y, tx, ty, x - tx, y - ty))
for row in rows:
    print("t %.2f amcl (%.3f, %.3f) truth (%.3f, %.3f) d (%+.3f, %+.3f)" % row)
