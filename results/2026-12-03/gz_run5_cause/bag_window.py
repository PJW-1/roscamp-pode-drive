"""run_5 bag에서 시각 구간의 토픽을 관제 기록 시각(t)으로 옮겨 JSON으로 낸다.

    bag_window.py <bag> <offset> <t0> <t1> <out.json>
offset = 벽시계 - 관제 t (launch 로그의 같은 사건 두 줄로 잰다)
"""
import json
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

bag, offset, t0, t1, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}
want = [n for n in types if any(n.endswith(s) for s in ("/sim/truth", "/cmd_vel", "/state", "/move_plan", "/scan", "/central/events"))]
reader.set_filter(rosbag2_py.StorageFilter(topics=want))
rows = []
while reader.has_next():
    topic, data, stamp = reader.read_next()
    t = stamp / 1e9 - offset
    if t < t0 or t > t1:
        continue
    msg = deserialize_message(data, get_message(types[topic]))
    if topic.endswith("/sim/truth"):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rows.append({"t": round(t, 3), "topic": topic, "x": p.x, "y": p.y, "yaw": yaw})
    elif topic.endswith("/cmd_vel"):
        rows.append({"t": round(t, 3), "topic": topic, "v": msg.linear.x, "w": msg.angular.z})
    elif topic.endswith("/scan"):
        rows.append({"t": round(t, 3), "topic": topic, "angle_min": msg.angle_min, "inc": msg.angle_increment,
                     "ranges": [None if not math.isfinite(r) else round(r, 3) for r in msg.ranges]})
    else:
        rows.append({"t": round(t, 3), "topic": topic, "msg": message_to_ordereddict(msg)})
json.dump(rows, open(out, "w"))
print(len(rows), "rows")
