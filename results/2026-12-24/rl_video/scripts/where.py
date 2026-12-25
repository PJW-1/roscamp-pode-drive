#!/usr/bin/env python3
"""출발 전(서 있을 때) 스캔 한 장으로 로봇과 상자가 정한 자리에 있는지 본다. 움직이지 않는다.
  python3 where.py pode2 "0.25 0.575 0" "0.855,0.404,0.945,0.544 1.355,0.614,1.445,0.754"
지도에 상자를 그려 넣고, 정한 출발점 둘레에서 스캔이 가장 잘 맞는 자세를 찾는다. 그 자세에서 상자마다 실제로 놓인 자리를 찾아
몇 cm 옮길지 알려 준다. 자세는 솎은 빔으로 맞추고(빠르게), 상자는 솎기 전 스캔 전부로 본다: 1.1 m 앞의 상자 2에는 솎으면 4~5개만 맞는다.
끝 코드: 0 맞음, 1 다름, 2 스캔 없음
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
FIT_BEAMS = 240  # 자세를 맞출 때 쓰는 빔 수
BOX_BEAMS = 8  # 상자에 맞을 빔이 이보다 적으면 맞다고 하지 않는다(솎기 전 스캔으로 센다. 상자 2는 실물 14개, Gazebo 12개)
ROBOT_M, ROBOT_DEG, BOX_M, SIDE_M = 0.03, 5.0, 0.015, 0.025  # 봐주는 폭: 로봇, 상자까지의 거리(멀면 SCALE만큼), 상자를 옮길 거리
SCALE = 0.02  # 라이다의 거리 배율이 1에서 벗어나는 폭. 실물 기록에서 0.984 ~ 1.013이었다
LOOK = 0.12  # 상자를 정한 자리에서 이만큼 안에서 찾는다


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
    def cost(x, y, yaw, thin):
        lx, ly = x - 0.017 * math.cos(yaw), y - 0.017 * math.sin(yaw)
        return float(np.minimum(np.abs(cast(world, lx, ly, bearings[::thin] + yaw)[0] - ranges[::thin]), 0.05).mean())
    best = (0.0, start)
    for step, turn, n, thin in ((0.02, 3.0, 4, 3), (0.005, 1.0, 3, 1), (0.0025, 0.5, 2, 1)):  # 거친 첫 단계는 빔을 1/3만 쓴다
        x, y, yaw = best[1]
        best = (cost(x, y, yaw, thin), best[1])
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                for k in range(-n, n + 1):
                    p = (x + i * step, y + j * step, yaw + math.radians(k * turn))
                    best = min(best, (cost(*p, thin), p))
    return best


def to_box(ox, oy, angles, box, dx, dy):
    """상자를 (dx, dy)만큼 옮겼을 때 빔마다 맞는 거리(안 맞으면 inf). dx, dy는 후보 배열이고 결과는 후보 x 빔"""
    c, s = (np.where(np.abs(v) < 1e-9, 1e-9, v) for v in (np.cos(angles), np.sin(angles)))
    dx, dy = np.reshape(dx, (-1, 1)), np.reshape(dy, (-1, 1))
    x0, x1 = (box[0] + dx - ox) / c, (box[2] + dx - ox) / c
    y0, y1 = (box[1] + dy - oy) / s, (box[3] + dy - oy) / s
    near = np.maximum(np.minimum(x0, x1), np.minimum(y0, y1))
    far = np.minimum(np.maximum(x0, x1), np.maximum(y0, y1))
    return np.where((far >= near) & (near > 0), near, np.inf)


def find_box(ranges, angles, ox, oy, rest, box):
    """상자가 정한 자리에서 (동쪽, 북쪽)으로 벗어난 m. 상자가 없을 때와 구별이 안 되면 None. rest는 이 상자를 뺀 지도의 거리"""
    wide = (box[0] - LOOK, box[1] - LOOK, box[2] + LOOK, box[3] + LOOK)
    see = to_box(ox, oy, angles, wide, 0, 0)[0] < rest
    r, a, rest = ranges[see], angles[see], rest[see]
    if not len(r):
        return None

    def cost(dx, dy):
        want = np.minimum(to_box(ox, oy, a, box, dx, dy), rest)
        return np.minimum(np.abs(want - r), 0.05).mean(axis=1) + 0.002 * np.hypot(dx, dy)  # 비기면 덜 옮긴 쪽
    at = np.zeros(2)
    for half, step in ((LOOK, 0.01), (0.01, 0.0025)):
        k = np.arange(-round(half / step), round(half / step) + 1) * step
        dx, dy = (v.ravel() for v in np.meshgrid(at[0] + k, at[1] + k))
        e = cost(dx, dy)
        at = np.array([dx[e.argmin()], dy[e.argmin()]])
    none = float(np.minimum(np.abs(rest - r), 0.05).mean())
    return at if e.min() < 0.6 * none else None


def move(east, north):
    """옮길 거리를 말로. 0.5 cm보다 작은 쪽은 뺀다"""
    parts = [f"{a if v > 0 else b} {abs(v) * 100:.1f} cm" for v, a, b in ((east, "동쪽으로", "서쪽으로"), (north, "북쪽으로", "남쪽으로"))
             if abs(v) >= 0.005]
    return ", ".join(parts)


def report(ranges, bearings, start, boxes):
    """(찍을 줄들, 괜찮은가). ranges는 솎지 않은 스캔이다"""
    world, n = load(boxes), max(1, len(ranges) // FIT_BEAMS)
    err, (x, y, yaw) = fit(world, ranges[::n], bearings[::n], start)
    dx, dy = x - start[0], y - start[1]
    turn = math.degrees(math.remainder(yaw - start[2], 2 * math.pi))
    ok = err < 0.015 and math.hypot(dx, dy) <= ROBOT_M and abs(turn) <= ROBOT_DEG
    todo = [p for p in (move(-dx, -dy), f"{'오른쪽' if turn > 0 else '왼쪽'}으로 {abs(turn):.0f}도 돌림" if abs(turn) >= 1 else "") if p]
    lines = [f"로봇: {'맞음' if ok else '다름'}. " + (("옮길 거리: " if not ok else "남은 차이: ") + ", ".join(todo) if todo else "차이 없음")
             + f" (빔 {len(ranges)}개, 평균 오차 {err * 100:.1f} cm)"]
    if err >= 0.015:
        lines.append("  스캔이 지도와 잘 안 맞는다: 로봇이 8 cm · 12도 넘게 벗어났거나 상자가 아닌 물건이 있다. 줄자로 다시 놓는다")
    ox, oy, angles = x - 0.017 * math.cos(yaw), y - 0.017 * math.sin(yaw), bearings + yaw
    want, what = cast(world, ox, oy, angles)
    for k, box in enumerate(boxes):
        on = what == 2 + k
        diff = float(np.median(ranges[on] - want[on])) if on.any() else math.inf
        off = find_box(ranges, angles, ox, oy, cast(load([b for b in boxes if b is not box]), ox, oy, angles)[0], box)
        if off is None:
            good, text = False, f"정한 자리 {LOOK * 100:.0f} cm 안에 안 보인다. 놓였는지, 앞을 가린 것이 없는지 본다"
        else:
            far = float(np.median(want[on])) if on.any() else 0.0
            good = bool(on.sum() >= BOX_BEAMS and abs(diff) <= max(BOX_M, SCALE * far) and max(abs(off)) <= SIDE_M)
            text = "맞음" if good else "다름. 옮길 거리: " + (move(*-off) or "1 cm 안쪽")
        ok = ok and good
        lines.append(f"상자 {k + 1}: {text} (맞을 빔 {on.sum()}개" + (f", 거리 차 가운데값 {diff * 100:+.1f} cm)" if on.any() else ")"))
    lines.append("자리 확인: " + ("맞음" if ok else "다름. 위에 적힌 대로 고쳐 놓는다"))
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
    return r[keep], b[keep]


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
