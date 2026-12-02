#!/usr/bin/env python3
"""스캔 한 장을 지도와 견줘 로봇이 어느 후보 자세에 있는지 본다(띄운 직후, 움직이기 전).
  python3 where.py pode2 "0.633 0.193 -0.655" "0.12 0.10 1.5708"
후보마다 지도에서 빔을 쏘아 실제 거리와의 차이 중앙값을 낸다. 가장 작은 후보가 맞는 자리다.
라이다는 base_footprint (-0.017, 0)에 yaw pi로 달렸다(FollowPathRL 로드 로그).
"""
import math
import sys
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAPS = Path(__file__).resolve().parents[5] / "tools/real_pode/maps"
RES, OX, OY = 0.01, -0.15, -0.15


def load():
    raw = (MAPS / "arena_v7_fine.pgm").read_bytes()
    parts = raw.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return w, h, parts[4][-w * h:]


def cast(grid, x, y, a, far=3.0):
    w, h, px = grid
    d = 0.0
    while d < far:
        cx = int((x + d * math.cos(a) - OX) / RES)
        cy = h - 1 - int((y + d * math.sin(a) - OY) / RES)
        if not (0 <= cx < w and 0 <= cy < h) or px[cy * w + cx] < 100:
            return d
        d += RES / 2
    return far


def main():
    ns = sys.argv[1]
    cands = [tuple(map(float, c.split())) for c in sys.argv[2:]]
    rclpy.init()
    node = rclpy.create_node("rl_where")
    got = []
    node.create_subscription(LaserScan, f"/{ns}/scan", got.append, qos_profile_sensor_data)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            break
    if not got:
        print("scan 없음")
        sys.exit(2)
    s = got[0]
    grid = load()
    step = max(1, len(s.ranges) // 90)
    best = None
    for x, y, yaw in cands:
        lx, ly = x - 0.017 * math.cos(yaw), y - 0.017 * math.sin(yaw)
        errs = []
        for i in range(0, len(s.ranges), step):
            r = s.ranges[i]
            if not (0.05 < r < 3.0):
                continue
            a = yaw + math.pi + s.angle_min + i * s.angle_increment
            errs.append(abs(r - cast(grid, lx, ly, a)))
        errs.sort()
        med = errs[len(errs) // 2] if errs else float("nan")
        print(f"후보 ({x:.3f}, {y:.3f}, {yaw:.3f}): 빔 {len(errs)}개, 차이 중앙값 {med * 100:.1f} cm")
        if best is None or med < best[0]:
            best = (med, (x, y, yaw))
    print(f"가장 맞는 후보: {best[1]}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
