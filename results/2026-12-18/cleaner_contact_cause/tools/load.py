"""판 폴더의 bag을 한 번 읽어 pickle로 둔다: 참 자세 · AMCL · cmd_vel · 길 · 전역 코스트맵(청소 로봇) · 사건."""
import math, pickle, sys
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, out = Path(sys.argv[1]), Path(sys.argv[2])
r = rb.SequentialCompressionReader()
r.open(rb.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
D = {"truth": {}, "amcl": {}, "cmd": {}, "plan": {}, "kept": {}, "gcm": {}, "events": []}
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
while r.has_next():
    topic, raw, ns = r.read_next()
    t = ns * 1e-9
    m = deserialize_message(raw, types[topic])
    if topic == "/central/events":
        D["events"].append((t, getattr(m, "source", ""), getattr(m, "code", ""), getattr(m, "detail", "")))
        continue
    robot, _, kind = topic[1:].partition("/")
    if kind == "sim/truth":
        p, q = m.pose.pose.position, m.pose.pose.orientation
        tw = m.twist.twist
        D["truth"].setdefault(robot, []).append((t, p.x, p.y, yaw_of(q), tw.linear.x, tw.angular.z))
    elif kind == "amcl_pose":
        p, q = m.pose.pose.position, m.pose.pose.orientation
        D["amcl"].setdefault(robot, []).append((t, p.x, p.y, yaw_of(q)))
    elif kind == "cmd_vel":
        D["cmd"].setdefault(robot, []).append((t, m.linear.x, m.angular.z))
    elif kind in ("plan", "plan_kept"):
        D["plan" if kind == "plan" else "kept"].setdefault(robot, []).append((t, [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
    elif kind == "global_costmap/costmap":
        if robot == "pode3":
            i = m.info
            D["gcm"].setdefault(robot, []).append((t, i.resolution, i.width, i.height, i.origin.position.x, i.origin.position.y, bytes(bytearray((v & 0xff) for v in m.data))))
pickle.dump(D, open(out, "wb"))
print(run.name, {k: ({r: len(v) for r, v in D[k].items()} if isinstance(D[k], dict) else len(D[k])) for k in D})
