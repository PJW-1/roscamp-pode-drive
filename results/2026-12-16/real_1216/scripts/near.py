#!/usr/bin/env python3
"""로봇 몸 가까이 온 라이다 점을 초마다 적는다: 자리(AMCL), 가장 가까운 점의 방위와 거리, 지도 좌표.  near.py <bag> <로봇> [가까움 m]"""
import math
import sys
import time

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, ns = sys.argv[1:3]
lim = float(sys.argv[3]) if len(sys.argv) > 3 else 0.085
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
mo = od = None
v = w = 0.0
rows, seen = [], np.zeros(72)
total = 0
while r.has_next():
    n, d, t = r.read_next()
    if n == f"/{ns}/tf":
        for g in deserialize_message(d, get_message(ty[n])).transforms:
            if g.child_frame_id.endswith("odom"):
                mo = (g.transform.translation.x, g.transform.translation.y, yaw(g.transform.rotation))
    elif n == f"/{ns}/odom":
        p = deserialize_message(d, get_message(ty[n])).pose.pose
        od = (p.position.x, p.position.y, yaw(p.orientation))
    elif n == f"/{ns}/cmd_vel":
        m = deserialize_message(d, get_message(ty[n]))
        m = getattr(m, "twist", m)
        v, w = m.linear.x, m.angular.z
    elif n == f"/{ns}/scan" and mo and od:
        m = deserialize_message(d, get_message(ty[n]))
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges)) + math.pi
        q = np.array(m.ranges, float)
        k = np.isfinite(q) & (q > .02) & (q < .5)
        x, y = q[k] * np.cos(a[k]) - .017, q[k] * np.sin(a[k])
        h, b = np.hypot(x, y), ((np.degrees(np.arctan2(y, x)) % 360) // 5).astype(int)
        for i in np.unique(b[h < lim]):
            seen[i] += 1
        total += 1
        c, s = math.cos(mo[2]), math.sin(mo[2])
        rows.append((t / 1e9, mo[0] + c * od[0] - s * od[1], mo[1] + s * od[0] + c * od[1], mo[2] + od[2], x, y, h, b, v, w))
own = set(np.nonzero(seen > 0.5 * total)[0])  # 늘 보이는 것은 자기 몸
print("자기 몸으로 본 방위(도):", sorted(int(i) * 5 for i in own))
last = None
for t, px, py, th, x, y, h, b, v, w in rows:
    k = ~np.isin(b, list(own | {(i + 1) % 72 for i in own} | {(i - 1) % 72 for i in own}))
    if not k.any():
        continue
    i = np.argmin(np.where(k, h, 9))
    if h[i] >= lim or (last and t - last < 0.5):
        continue
    last = t
    c, s = math.cos(th), math.sin(th)
    print(f"{time.strftime('%H:%M:%S', time.localtime(t))} 자리 ({px:.2f}, {py:.2f}) {math.degrees(math.remainder(th, 2*math.pi)):+.0f}도 | 가장 가까운 점 {h[i]*100:.1f} cm 방위 {math.degrees(math.atan2(y[i], x[i])):+.0f}도 지도 ({px+c*x[i]-s*y[i]:.2f}, {py+s*x[i]+c*y[i]:.2f}) | 명령 v {v:.2f} w {w:+.2f}")
