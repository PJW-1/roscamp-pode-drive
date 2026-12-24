#!/usr/bin/env python3
"""출발 전(서 있을 때) 스캔 한 장으로 로봇과 상자가 정한 자리에 있는지 본다. 움직이지 않는다.
  python3 where.py pode2 "0.49 0.625 1.9199" "0.78,0.644,0.92,0.734 0.53,0.395,0.67,0.485"
지도에 상자를 그려 넣고, 정한 출발점 둘레에서 스캔이 가장 잘 맞는 자세를 찾는다. 그 자세에서 상자에 맞은 빔의 거리 차를 낸다.
라이다는 base_footprint (-0.017, 0)에 yaw pi로 달렸다(12-02 FollowPathRL 로드 로그).
"""
import math
import sys
from pathlib import Path

import numpy as np

MAPS = Path(__file__).resolve().parents[4] / "tools/real_pode/maps"
RES, OX, OY = 0.01, -0.15, -0.15
STEP = 0.004
FAR = 2.0


def load(boxes):
    """0 빈 곳, 1 지도의 벽 · 진열대, 2부터 상자"""
    raw = (MAPS / "arena_v7_fine.pgm").read_bytes()
    parts = raw.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    grid = (np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w)[::-1] < 100).astype(np.uint8)
    fine = np.kron(grid, np.ones((4, 4), np.uint8))  # 2.5 mm 칸
    r = RES / 4
    for k, (x0, y0, x1, y1) in enumerate(boxes):
        fine[round((y0 - OY) / r):round((y1 - OY) / r), round((x0 - OX) / r):round((x1 - OX) / r)] = 2 + k
    return fine, r


def cast(world, x, y, angles):
    """각 빔이 맞는 거리와 맞은 것의 번호"""
    grid, r = world
    d = np.arange(0.03, FAR, STEP)
    px = np.floor((x + np.outer(np.cos(angles), d) - OX) / r).astype(int).clip(0, grid.shape[1] - 1)
    py = np.floor((y + np.outer(np.sin(angles), d) - OY) / r).astype(int).clip(0, grid.shape[0] - 1)
    hit = grid[py, px]
    first = np.argmax(hit > 0, axis=1)
    rows = np.arange(len(angles))
    return np.where(hit[rows, first] > 0, d[first], FAR), hit[rows, first]


def fit(world, ranges, bearings, start):
    """정한 자세 둘레(±8 cm, ±12도)에서 잘린 평균 오차가 가장 작은 자세"""
    def cost(x, y, yaw):
        lx, ly = x - 0.017 * math.cos(yaw), y - 0.017 * math.sin(yaw)
        return float(np.minimum(np.abs(cast(world, lx, ly, bearings + yaw)[0] - ranges), 0.05).mean())
    best = (cost(*start), start)
    for step, turn, n in ((0.02, 3.0, 4), (0.005, 1.0, 3), (0.0025, 0.5, 2)):
        x, y, yaw = best[1]
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                for k in range(-n, n + 1):
                    p = (x + i * step, y + j * step, yaw + math.radians(k * turn))
                    best = min(best, (cost(*p), p))
    return best


def report(ranges, bearings, start, boxes):
    """(찍을 줄들, 괜찮은가)"""
    world = load(boxes)
    err, (x, y, yaw) = fit(world, ranges, bearings, start)
    dx, dy = x - start[0], y - start[1]
    turn = math.degrees(math.remainder(yaw - start[2], 2 * math.pi))
    ok = err < 0.015 and math.hypot(dx, dy) <= 0.03 and abs(turn) <= 5.0
    lines = [f"로봇: 정한 출발점에서 동쪽 {dx * 100:+.1f} cm, 북쪽 {dy * 100:+.1f} cm, 방향 {turn:+.1f}도 "
             f"(빔 {len(ranges)}개, 평균 오차 {err * 100:.1f} cm)"]
    want, what = cast(world, x - 0.017 * math.cos(yaw), y - 0.017 * math.sin(yaw), bearings + yaw)
    for k in range(len(boxes)):
        on = what == 2 + k
        diff = ranges[on] - want[on]
        good = on.sum() >= 5 and abs(np.median(diff)) <= 0.015
        ok = ok and bool(good)
        lines.append(f"상자 {k + 1}: 맞을 빔 {on.sum()}개" + (
            f", 잰 거리 − 정한 거리 가운데값 {np.median(diff) * 100:+.1f} cm(+면 더 멀리 있음)" if on.any() else ""))
    lines.append("자리 확인: " + ("맞음" if ok else "다름. 위 줄을 보고 로봇이나 상자를 고쳐 놓는다"))
    return lines, ok


def scan_of(ns):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("rl_where")
    got = []
    node.create_subscription(LaserScan, f"/{ns}/scan", got.append, qos_profile_sensor_data)
    for _ in range(200):
        rclpy.spin_once(node, timeout_sec=0.1)
        if len(got) >= 5:
            break
    node.destroy_node()
    rclpy.try_shutdown()
    if not got:
        return None
    s = got[-1]
    r = np.median([m.ranges for m in got if len(m.ranges) == len(s.ranges)], axis=0)
    b = math.pi + s.angle_min + np.arange(len(r)) * s.angle_increment
    keep = np.isfinite(r) & (r > 0.09) & (r < FAR - 0.1)  # 9 cm 안은 자기 몸
    r, b = r[keep], b[keep]
    n = max(1, len(r) // 240)
    return r[::n], b[::n]


def main():
    start = tuple(map(float, sys.argv[2].split()))
    boxes = [tuple(map(float, b.split(","))) for b in sys.argv[3].split()]
    got = scan_of(sys.argv[1])
    if got is None:
        print("scan 없음")
        return 2
    lines, ok = report(*got, start, boxes)
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
