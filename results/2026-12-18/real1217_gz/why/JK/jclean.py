#!/usr/bin/env python3
"""jclean.py <판> <운반 로봇> <멈춘 시각>: 멈추기 전 청소 로봇(pode3)이 멈춘 자리 앞 (0.60, 0.24) 0.15 m 안에 있던 때와,
그때 운반 로봇의 자리(로컬 비용 지도 2 x 2 m 창 안인지, 거리)."""
import math, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, car, T = sys.argv[1], sys.argv[2], float(sys.argv[3])
C = (0.60, 0.24)
folder = Path.home() / "gz_runs/real1217_1218" / run
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
tr = {"pode3": [], car: []}
while reader.has_next():
    topic, raw, ns = reader.read_next()
    p = topic.split("/")
    if topic.endswith("/sim/truth") and p[1] in tr:
        m = deserialize_message(raw, types[topic]); s = m.header.stamp
        tr[p[1]].append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y))
ck = [x[0] for x in tr[car]]
last = -9
for t, x, y in tr["pode3"]:
    if t > T: break
    if math.hypot(x - C[0], y - C[1]) < 0.15 and t - last >= 1.0:
        c = tr[car][max(0, bisect_right(ck, t) - 1)]
        inwin = abs(x - c[1]) < 1.0 and abs(y - c[2]) < 1.0
        print(f"  {t:.1f} pode3 ({x:.3f},{y:.3f})  {car} ({c[1]:.3f},{c[2]:.3f}) dist {math.hypot(x-c[1], y-c[2]):.2f} m, in local window {inwin}")
        last = t
