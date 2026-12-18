#!/usr/bin/env python3
"""jgrid.py <판> <로봇> <t> [x0 x1 y0 y1]: 그 시각 전역 비용 지도를 글자 그림으로(2 cm 칸).
#=판 내내 90 % 넘게 막힌 칸(지도·상자), o=그때만 막힌 칸(100), +=99(inscribed), :=50~98, R=로봇 참 자리, *=다른 로봇, .=plan_kept"""
import math, sys
from bisect import bisect_right
from pathlib import Path
import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
run, robot, T = sys.argv[1], sys.argv[2], float(sys.argv[3])
x0, x1, y0, y1 = (float(v) for v in sys.argv[4:8]) if len(sys.argv) > 4 else (0.3, 1.0, 0.0, 0.6)
folder = Path.home() / "gz_runs/real1217_1218" / run
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
truth = {}; freq = None; nfr = 0; best = None; plan = None
while reader.has_next():
    topic, raw, ns = reader.read_next()
    if topic.endswith("/sim/truth"):
        m = deserialize_message(raw, types[topic]); s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
        if t <= T: truth[topic.split("/")[1]] = (m.pose.pose.position.x, m.pose.pose.position.y)
    elif topic == f"/{robot}/global_costmap/costmap":
        m = deserialize_message(raw, types[topic]); s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
        a = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        if freq is None: freq = np.zeros(a.shape)
        freq += (a == 100); nfr += 1
        if t <= T: best = (t, a, m.info)
    elif topic == f"/{robot}/plan_kept":
        m = deserialize_message(raw, types[topic])
        if best is not None and best[0] <= T + 0.01: plan = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
freq /= nfr
t, a, info = best
res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
print(f"{run} {robot} costmap t={t:.1f} (asked {T}), robots {truth}")
step = 0.02
pc = set((round(x / step), round(y / step)) for x, y in (plan or []))
y = y1
while y >= y0 - 1e-9:
    row = f"{y:4.2f} "
    x = x0
    while x <= x1 + 1e-9:
        i, j = int((x - ox) / res), int((y - oy) / res)
        blk = a[j:j + 2, i:i + 2]; fr = freq[j:j + 2, i:i + 2]
        ch = " "
        if (blk == 100).any(): ch = "#" if (fr[blk == 100] > 0.9).all() else "o"
        elif (blk == 99).any(): ch = "+"
        elif (blk >= 50).any(): ch = ":"
        if (round(x / step), round(y / step)) in pc and ch == " ": ch = "."
        for r, (rx, ry) in truth.items():
            if abs(rx - x) < step / 2 and abs(ry - y) < step / 2: ch = "R" if r == robot else "*"
        row += ch; x += step
    print(row); y -= step
print("     " + "".join(str(int(round((x0 + k * step) * 10)) % 10) if k % 5 == 0 else " " for k in range(int((x1 - x0) / step) + 1)))
