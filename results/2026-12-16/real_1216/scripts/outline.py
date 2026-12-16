#!/usr/bin/env python3
"""라이다 점이 로봇 몸 윤곽(몸통 + 바퀴)에서 얼마나 떨어졌는지 적는다. 음수면 윤곽 안.  outline.py <bag> <로봇> <시작 HH:MM:SS> <끝> [간격 m]"""
import math
import sys
import time

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# pode_nav_config/test/test_nav_config.py의 BODY_OUTLINE과 바퀴
BODY = [(0.0387, 0.0197), (0.0364, 0.0274), (0.0177, 0.0391), (-0.0447, 0.0473), (-0.0700, 0.0399), (-0.0734, 0.0378),
        (-0.0745, 0.0347), (-0.0745, -0.0349), (-0.0734, -0.0378), (-0.0700, -0.0399), (0.0184, -0.0386),
        (0.0363, -0.0276), (0.0387, -0.0192)]
PARTS = {"몸통": BODY, "왼바퀴": [(0.028, 0.0405), (0.028, 0.055), (-0.028, 0.055), (-0.028, 0.0405)],
         "오른바퀴": [(0.028, -0.055), (0.028, -0.0405), (-0.028, -0.0405), (-0.028, -0.055)]}


def signed(poly, x, y):
    ins, best = np.zeros(len(x), bool), np.full(len(x), 9.0)
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if y1 != y2:
            ins ^= ((y1 > y) != (y2 > y)) & (x < x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        k = np.clip(((x - x1) * (x2 - x1) + (y - y1) * (y2 - y1)) / ((x2 - x1) ** 2 + (y2 - y1) ** 2), 0, 1)
        best = np.minimum(best, np.hypot(x - x1 - k * (x2 - x1), y - y1 - k * (y2 - y1)))
    return np.where(ins, -best, best)


bag, ns, a, b = sys.argv[1:5]
lim = float(sys.argv[5]) if len(sys.argv) > 5 else 0.015
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
last = 0
while r.has_next():
    n, d, t = r.read_next()
    if n != f"/{ns}/scan":
        continue
    h = time.strftime("%H:%M:%S", time.localtime(t / 1e9))
    if not a <= h <= b:
        continue
    m = deserialize_message(d, get_message(ty[n]))
    g = m.angle_min + m.angle_increment * np.arange(len(m.ranges)) + math.pi
    q = np.array(m.ranges, float)
    k = np.isfinite(q) & (q > .02) & (q < .3)
    x, y = q[k] * np.cos(g[k]) - .017, q[k] * np.sin(g[k])
    if not k.any():
        continue
    e, part, i = min((s[j], p, j) for p, s in ((p, signed(v, x, y)) for p, v in PARTS.items()) for j in [int(np.argmin(s))])
    if e < lim and t / 1e9 - last > 0.45:
        last = t / 1e9
        print(f"{h} {part} 틈 {e*100:+.1f} cm, 몸 좌표 앞 {x[i]*100:+.1f} 왼 {y[i]*100:+.1f} cm ({'앞' if x[i] > .015 else '뒤' if x[i] < -.03 else '가운데'}{'왼' if y[i] > 0 else '오른'}쪽)")
