"""bag의 /<robot>/plan 가운데 [t0, t1] 초(bag 시각) 것만: 점 수 · 처음 · 끝 · (1.55~1.80, 0.40~0.48) 틈을 지나는 점. 사용: planpeek.py <판> <robot> <t0> <t1>"""
import sys
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, robot, a, b = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
topic_want = f"/{robot}/plan"
t0 = None
last = -9
while rd.has_next():
    topic, data, t = rd.read_next()
    t0 = t if t0 is None else t0
    s = (t - t0) / 1e9
    if topic != topic_want or not a <= s <= b or s - last < 3:
        continue
    last = s
    msg = deserialize_message(data, get_message(types[topic]))
    pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
    gap = [q for q in pts if 1.55 <= q[0] <= 1.80 and 0.40 <= q[1] <= 0.48]
    mid = pts[len(pts) // 2] if pts else None
    print(f"{s:6.1f} n={len(pts)} from {pts[0] if pts else None} mid {mid} to {pts[-1] if pts else None} gap_pts={len(gap)} {gap[:1]}")
