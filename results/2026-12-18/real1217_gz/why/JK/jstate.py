#!/usr/bin/env python3
"""jstate.py <판> <로봇> <t0> <t1>: /<로봇>/state의 상태 · 장애물 자리(로컬 비용 지도에서 pode_fsm이 본 것) · local_yield · detail이
바뀔 때마다 적는다. 시각은 메시지 stamp."""
import sys, math
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, robot, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
folder = Path.home() / "gz_runs/real1217_1218" / run
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
reader.set_filter(rb.StorageFilter(topics=[f"/{robot}/state"]))
prev = None
while reader.has_next():
    topic, raw, ns = reader.read_next()
    m = deserialize_message(raw, types[topic]); t = m.stamp.sec + m.stamp.nanosec * 1e-9
    if not (t0 <= t <= t1): continue
    key = (m.state, round(m.obstacle_x, 3), round(m.obstacle_y, 3), m.obstacle_kind, m.local_yield, m.detail)
    if key != prev:
        print(f"  {t:.2f} pose=({m.pose.x:.3f},{m.pose.y:.3f},{math.degrees(m.pose.theta):.0f}) {m.state} obstacle=({m.obstacle_x:.3f},{m.obstacle_y:.3f}) {m.obstacle_kind!r} yield={m.local_yield!r} detail={m.detail!r}")
        prev = key
