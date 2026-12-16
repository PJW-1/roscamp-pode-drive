#!/usr/bin/env python3
"""WORK 도킹마다 90도 돌기(TURN_SIDE)에서 바퀴와 라이다로 잰 각도를 견준다.  dock_turn.py <bag> <로봇> <관제 로그>"""
import math
import re
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, ns, log = sys.argv[1:]
ph = [(float(t), p) for t, p in re.findall(rf"\[(\d+\.\d+)\] \[{ns}\.dock_server\]: DOCK phase=(\w+) robot=/{ns} dock_id=WORK",
                                           re.sub(r"\x1b\[[0-9;]*m", "", open(log, encoding="utf-8").read()))]
runs = [(t, next((b for b, q in ph if b > t and q == "MOVE_SIDE"), t + 14), next((b for b, q in ph if b > t and q == "SETTLE"), t + 17))
        for t, p in ph if p == "TURN_SIDE"]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
scans, odom = [], []
while r.has_next():
    n, d, t = r.read_next()
    t /= 1e9
    if not any(a - 1 < t < c + 1 for a, _, c in runs):
        continue
    if n == f"/{ns}/scan":
        m = deserialize_message(d, get_message(ty[n]))
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges)) + math.pi
        v = np.array(m.ranges, float)
        k = np.isfinite(v) & (v > .02) & (v < 3)
        x, y = v[k] * np.cos(a[k]) - .017, v[k] * np.sin(a[k])
        b, h = (np.degrees(np.arctan2(y, x)) % 360).astype(int), np.hypot(x, y)
        z = np.full(360, np.nan)
        for i in np.unique(b):
            z[i] = np.median(h[b == i])
        scans.append((t, np.minimum(z, 1.0)))
    elif n == f"/{ns}/odom":
        q = deserialize_message(d, get_message(ty[n])).pose.pose.orientation
        odom.append((t, 2 * math.atan2(q.z, q.w)))


def lidar(t0, t1):
    acc, prev = 0, min(scans, key=lambda s: abs(s[0] - t0))
    for s in (s for s in scans if t0 < s[0] <= t1):
        g = min((np.nanmean(np.minimum(abs(np.roll(s[1], k) - prev[1]), .1)), abs(k), k) for k in range(-14, 15))[2]
        if abs(g) >= 4 or s[0] - prev[0] > 1.5:
            acc, prev = acc + g, s
    return acc


def wheel(t0, t1):
    o = [y for t, y in odom if t0 <= t <= t1]
    return math.degrees(sum(math.remainder(b - a, 2 * math.pi) for a, b in zip(o, o[1:])))


for i, (a, b, c) in enumerate(runs, 1):
    z = min(scans, key=lambda s: abs(s[0] - c))[1]
    near = [100 * np.nanmin(z[[(e + d) % 360 for d in range(-20, 21)]]) for e in (0, 90, 180, 270)]
    print(f"{ns} WORK {i}: 돌기 바퀴 {wheel(a, b):+.0f}도 라이다 {lidar(a, b):+.0f}도, 마무리까지 라이다 {lidar(a, c):+.0f}도 | 끝 자세 앞 {near[0]:.0f} 왼 {near[1]:.0f} 뒤 {near[2]:.0f} 오른 {near[3]:.0f} cm")
