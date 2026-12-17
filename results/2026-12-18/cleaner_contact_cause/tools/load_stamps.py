"""참 자세 · AMCL을 메시지 머리 시각(시뮬 시각)과 받은 시각 둘 다로 둔다."""
import math, pickle, sys
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, out = Path(sys.argv[1]), Path(sys.argv[2])
r = rb.SequentialCompressionReader()
r.open(rb.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(rb.StorageFilter(topics=[f"/pode{i}/{k}" for i in (1, 2, 3) for k in ("sim/truth", "amcl_pose")]))
D = {}
while r.has_next():
    topic, raw, ns = r.read_next()
    m = deserialize_message(raw, types[topic])
    st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    p, q = m.pose.pose.position, m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    robot, _, kind = topic[1:].partition("/")
    D.setdefault((robot, kind), []).append((st, ns * 1e-9, p.x, p.y, yaw))
pickle.dump(D, open(out, "wb"))
print(run.name, {k: len(v) for k, v in D.items()})
