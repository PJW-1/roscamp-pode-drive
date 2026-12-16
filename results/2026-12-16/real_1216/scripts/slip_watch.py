#!/usr/bin/env python3
"""바퀴는 도는데 라이다에 보이는 주변이 그대로면 알린다(벽에 걸려 헛도는 것). 읽기만 한다.

  slip_watch.py pode1 pode2                 # 실물
  slip_watch.py --bag <bag 폴더> pode3      # 기록으로 확인
"""
import math
import sys
import time

import numpy as np

WIN, MOVE_M, TURN_DEG, SAME_M = 3.0, 0.12, 35.0, 0.012


def profile(m):
    a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
    r = np.array(m.ranges, float)
    k = np.isfinite(r) & (r > 0.02)
    z = np.full(180, np.nan)
    b = ((np.degrees(a[k]) % 360) // 2).astype(int) % 180
    for i in np.unique(b):
        z[i] = np.median(r[k][b == i])
    return np.minimum(z, 1.0)


class Watch:
    def __init__(self, name):
        self.name, self.scans, self.odom, self.last, self.on = name, [], [], -99.0, False

    def add_odom(self, t, m):
        p = m.pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        if self.odom:
            _, x, y, w, s, a = self.odom[-1]
            s += math.hypot(p.position.x - x, p.position.y - y)
            a += abs(math.remainder(yaw - w, 2 * math.pi))
        else:
            s = a = 0.0
        self.odom.append((t, p.position.x, p.position.y, yaw, s, a))
        while self.odom[0][0] < t - WIN - 1:
            self.odom.pop(0)

    def add_scan(self, t, m):
        self.scans.append((t, profile(m)))
        while self.scans[0][0] < t - WIN:
            self.scans.pop(0)
        if t - self.last < 1 or len(self.odom) < 2 or t - self.scans[0][0] < WIN - 0.5:
            return None
        self.last = t
        old = min(self.odom, key=lambda o: abs(o[0] - self.scans[0][0]))
        move, turn = self.odom[-1][4] - old[4], math.degrees(self.odom[-1][5] - old[5])
        diff = float(np.nanmedian(abs(self.scans[-1][1] - self.scans[0][1])))
        stuck = (move > MOVE_M or turn > TURN_DEG) and diff < SAME_M
        if stuck == self.on:
            return None
        self.on = stuck
        if not stuck:
            return f"{self.name} 다시 움직임"
        return f"!! {self.name} 헛돎 의심: {WIN:.0f}초에 바퀴 {move * 100:.0f} cm · {turn:.0f}도, 라이다 변화 {diff * 100:.1f} cm"


def show(t, s):
    if s:
        print(time.strftime("%H:%M:%S", time.localtime(t)), s, flush=True)


def from_bag(path, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    w = Watch(ns)
    while r.has_next():
        n, d, t = r.read_next()
        if n == f"/{ns}/odom":
            w.add_odom(t / 1e9, deserialize_message(d, get_message(ty[n])))
        elif n == f"/{ns}/scan":
            show(t / 1e9, w.add_scan(t / 1e9, deserialize_message(d, get_message(ty[n]))))


def live(names):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data as qos
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("slip_watch")
    for n in names:
        w = Watch(n)
        node.create_subscription(Odometry, f"/{n}/odom", lambda m, w=w: w.add_odom(time.time(), m), qos)
        node.create_subscription(LaserScan, f"/{n}/scan",
                                 lambda m, w=w: show(time.time(), w.add_scan(time.time(), m)), qos)
    rclpy.spin(node)


if __name__ == "__main__":
    if sys.argv[1] == "--bag":
        from_bag(sys.argv[2], sys.argv[3])
    else:
        live(sys.argv[1:])
