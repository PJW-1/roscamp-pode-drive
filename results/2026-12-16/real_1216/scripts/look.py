#!/usr/bin/env python3
"""지금 라이다로 본 방위별 가장 가까운 거리(cm). W에 제대로 서면 앞 13~14, 왼앞 43, 오른 6~7이다(na5 pode3 첫 도킹)."""
import math
import sys

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init()
node = rclpy.create_node("look")
got = []
node.create_subscription(LaserScan, f"/{sys.argv[1]}/scan", got.append, qos_profile_sensor_data)
for _ in range(100):
    rclpy.spin_once(node, timeout_sec=0.1)
    if got:
        break
m = got[-1]
r = np.array(m.ranges, float)
a = m.angle_min + m.angle_increment * np.arange(len(r)) + math.pi
k = np.isfinite(r) & (r > 0.02) & (r < 3)
x, y = r[k] * np.cos(a[k]) - 0.017, r[k] * np.sin(a[k])
b, d = np.degrees(np.arctan2(y, x)) % 360, np.hypot(x, y) * 100
print(sys.argv[1], " ".join(f"{n} {d[np.abs((b - c + 180) % 360 - 180) < 20].min():.0f}" for n, c in
      (("앞", 0), ("왼앞", 45), ("왼", 90), ("왼뒤", 135), ("뒤", 180), ("오른뒤", 225), ("오른", 270), ("오른앞", 315))
      if (np.abs((b - c + 180) % 360 - 180) < 20).any()))
