"""발자국 판정(block_footprint) 한 번 시간. PC 선별용이고 Pi 합격이 아니다.

  python3 results/2026-12-04/obstacle_footprint/pc_timing/fp_timing.py pode/pode_fsm

배치(3 m x 3 m, 0.025 m 칸, 원점 (-1.5, -1.5)):
  empty  치명 칸 없음
  box    경로 옆 0.10 m에 0.1 m 상자(닿음)
  walls  45도 곧은 경로 양옆에 몸에 닿지 않는 벽 띠(칸 사각형과 경로 선 사이 0.060~0.11 m).
         45도라 자세 둘레 사각형이 헐거워 빨리 거르지 못하고, 닿지 않아 끝까지 본다.
         지금 자리와 경로 끝 0.105 m 안 칸은 뺀다(제자리 회전 자세에도 닿지 않게).
  arc    반지름 0.3 m 원호 경로(굽은 구간은 0.01 m · 0.1 rad로 나뉘어 자세가 가장 많다) 양옆에
         같은 식의 닿지 않는 벽 띠(경로에서 0.075~0.12 m)
모드: off(지금 판정만), on_path(발자국, 경로 자세만),
  on_turns(지금 자세 + 90도 제자리 회전 + 끝 회전 90도).
이 배치들의 p95는 그 배치의 측정치다. 최악을 입증한 것이 아니다(다른 비충돌 치명 칸 배치나
더 많은 자세가 더 비쌀 수 있다).
"""
import math
import statistics
import sys
import time

sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else "pode/pode_fsm")
from pode_fsm.costmap import Grid, blocked_on, footprint_poses  # noqa: E402

RES, N, ORG = 0.025, 120, -1.5
A = math.pi / 4


def grid(lethal):
    data = [0] * (N * N)
    for i, j in lethal:
        data[j * N + i] = 100
    return Grid(RES, ORG, ORG, 0.0, N, N, data)


def centre(i, j):
    return (ORG + (i + 0.5) * RES, ORG + (j + 0.5) * RES)


straight = [(k * 0.02 * math.cos(A), k * 0.02 * math.sin(A)) for k in range(26)]
R = 0.3
arc = [(R * math.sin(k * 0.02 / R), R - R * math.cos(k * 0.02 / R)) for k in range(26)]
half = RES / 2 * (abs(math.sin(A)) + abs(math.cos(A)))


def cells(path, keep):
    out = set()
    for i in range(N):
        for j in range(N):
            x, y = centre(i, j)
            near_ends = min(math.dist((x, y), path[0]), math.dist((x, y), path[-1])) < 0.105
            if not near_ends and keep(x, y):
                out.add((i, j))
    return out


def straight_wall(x, y):
    along = x * math.cos(A) + y * math.sin(A)
    side = abs(-x * math.sin(A) + y * math.cos(A)) - half
    return -0.1 <= along <= 0.6 and 0.060 <= side <= 0.11


def arc_wall(x, y):
    ang = math.atan2(x, R - y)
    gap = abs(math.hypot(x, y - R) - R) - RES / math.sqrt(2.0)
    return -0.3 <= ang <= 0.5 / R + 0.3 and 0.075 <= gap <= 0.12


def box(x, y):
    bx, by = 0.25 * math.cos(A) - 0.10 * math.sin(A), 0.25 * math.sin(A) + 0.10 * math.cos(A)
    return abs(x - bx) <= 0.05 and abs(y - by) <= 0.05


cases = {"empty": (straight, grid(set())), "box": (straight, grid(cells(straight, box))),
         "walls": (straight, grid(cells(straight, straight_wall))),
         "arc": (arc, grid(cells(arc, arc_wall)))}


def run(path, g, footprint, pose, end_yaw, n=2000):
    ts = []
    for _ in range(n):
        t = time.perf_counter()
        hit = blocked_on(g, path, footprint, 0.0, pose, end_yaw)
        ts.append((time.perf_counter() - t) * 1e3)
    ts.sort()
    return hit, statistics.fmean(ts), ts[len(ts) // 2], ts[int(len(ts) * 0.95)], ts[-1]


print("case mode hit mean_ms p50_ms p95_ms max_ms lethal poses")
for name, (path, g) in cases.items():
    lethal = sum(1 for v in g.data if v == 100)
    h0 = math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    pose = (path[0][0], path[0][1], h0 + math.pi / 2)  # 경로 방향보다 90도 돌아 있다
    end_yaw = h0 - math.pi / 2
    for fp, p, e, label in ((False, None, None, "off"), (True, None, None, "on_path"),
                            (True, pose, end_yaw, "on_turns")):
        hit, mean, p50, p95, mx = run(path, g, fp, p, e)
        count = len(footprint_poses(path, p, e)) if fp else 0
        print(f"{name} {label} {hit} {mean:.3f} {p50:.3f} {p95:.3f} {mx:.3f} {lethal} {count}")
