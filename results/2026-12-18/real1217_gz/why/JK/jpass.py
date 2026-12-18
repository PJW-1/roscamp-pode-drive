#!/usr/bin/env python3
"""jpass.py <판>...: 운반 로봇이 (0.54, 0.238) 8 cm 안을 지난 때마다 머문 시간, 들어올 때 방향, 그때 plan_kept가
x 0.60 ~ 0.80에서 지나는 y(길 모양)를 적는다."""
import math, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
P = (0.54, 0.238)
for run in sys.argv[1:]:
    folder = Path.home() / "gz_runs/real1217_1218" / run
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth = {"pode1": [], "pode2": []}; plans = {"pode1": [], "pode2": []}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        p = topic.split("/")
        if p[1] not in truth: continue
        if topic.endswith("/sim/truth"):
            m = deserialize_message(raw, types[topic]); s = m.header.stamp; q = m.pose.pose.orientation
            truth[p[1]].append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)))
        elif topic.endswith("/plan_kept"):
            m = deserialize_message(raw, types[topic]); s = m.header.stamp
            plans[p[1]].append((s.sec + s.nanosec * 1e-9, [(q.pose.position.x, q.pose.position.y) for q in m.poses]))
    print(f"== {run}")
    for r in truth:
        inside = None
        for t, x, y, yaw in truth[r]:
            d = math.hypot(x - P[0], y - P[1])
            if d < 0.08 and inside is None: inside = (t, x, y, yaw)
            if d >= 0.08 and inside is not None:
                t0 = inside[0]
                pl = [pp for tp, pp in plans[r] if tp <= t0]
                pl = pl[-1] if pl else []
                ys = [f"{py:.2f}@{px:.2f}" for px, py in pl if 0.6 <= px <= 0.8][::6]
                print(f"  {r} {t0:.1f}-{t:.1f} ({t - t0:.1f} s) in yaw {math.degrees(inside[3]):.0f} out ({x:.2f},{y:.2f}); plan y@x {' '.join(ys)}")
                inside = None
