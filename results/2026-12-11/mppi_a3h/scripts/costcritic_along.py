#!/usr/bin/env python3
"""A3g 장애물 옆 감속 원인 확인용 기록 도구(기준 docs/mppi_a3h_criteria_2026-12-11.md 2.3절, 준비만: 아직 판 bag에 돌려 보지 않았다).

명령마다 "그 뒤 실제로 간 길"에 MPPI CostCritic 식을 대어 본 값과 명령 속도 · 라이다 최솟값을 한 줄로 낸다.
  source /opt/ros/jazzy/setup.bash
  python3 costcritic_along.py --cell ~/gz_runs/mppi_a3h_2026-12-11/sim/A3h_side --ctl FollowPathMPPI_G_settle_A3_e_f_g \\
      --out cc_side_a3g.csv
- 길: bag의 /pode1/odom 자세(odom 틀)로 명령 시각부터 time_steps · model_dt(56 · 0.05 = 2.8 s)를 0.1 s(trajectory_point_step 2)마다.
- costmap: 명령 시각 직전 /pode1/local_costmap/costmap(odom 틀, always_send_full_costmap). OccupancyGrid 값은 원래 비용을
  1 + 97 · (c - 1) // 251로 줄인 값이라 되돌린 비용은 ±3 정도 틀린다(to_raw).
- CostCritic 식(Nav2 Jazzy cost_critic, 이 브랜치 A3g 값): 점마다 비용 ≥ 253이면 critical_cost 300, 아니면 그 비용(goal
  near_goal_distance 0.3 m 안이면 더하지 않음), 254는 충돌. 합 × cost_weight / 점 수. 발자국 검사는 하지 않는다(근사).
이 값은 MPPI가 실제로 고른 궤적의 점수가 아니라 "간 길의 비용"이다. 고른 궤적은 visualize를 켜야 나오는데 Pi 4 · 시뮬 부하가 커서 쓰지 않는다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

HORIZON_S = 56 * 0.05
STEP_S = 0.1
CRITICAL, NEAR_GOAL_M, WEIGHT = 300.0, 0.3, 1.0


def to_raw(occ: int) -> int:
    """OccupancyGrid 값 → Nav2 비용(근사). 99 → 253, 100 → 254, -1 → 255."""
    if occ < 0:
        return 255
    if occ >= 99:
        return 253 if occ == 99 else 254
    return 0 if occ == 0 else 1 + math.ceil((occ - 1) * 251 / 97)


def cell_cost(grid, x, y):
    res, ox, oy, w, h, data = grid
    i, j = math.floor((x - ox) / res), math.floor((y - oy) / res)
    if not (0 <= i < w and 0 <= j < h):
        return None
    return to_raw(data[j * w + i])


def critic_cost(points, grid, goal_xy, weight=WEIGHT):
    """points = [(x, y)] costmap 틀. (평균 비용 × weight, 충돌 여부). 바깥 점은 센다."""
    total, n = 0.0, 0
    for x, y in points:
        c = cell_cost(grid, x, y)
        n += 1
        if c is None or c == 0:
            continue
        if c == 254:
            return None, True
        if c >= 253:
            total += CRITICAL
        elif goal_xy is None or math.hypot(x - goal_xy[0], y - goal_xy[1]) > NEAR_GOAL_M:
            total += c
    return (weight * total / n if n else None), False


def future(odom, t, horizon=HORIZON_S, step=STEP_S):
    """odom = [(t, x, y)] 시간 차례. t부터 horizon까지 step마다 직전 자세."""
    ts = [p[0] for p in odom]
    out, k = [], 0
    while k * step <= horizon + 1e-9:
        i = bisect.bisect_right(ts, t + k * step) - 1
        if i < 0 or ts[-1] < t + k * step:
            break
        out.append(odom[i][1:3])
        k += 1
    return out


def read_bag(bag: Path):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import OccupancyGrid, Odometry
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
    odom, grids = [], []
    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic.endswith("/odom"):
            m = deserialize_message(raw, Odometry)
            odom.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x, m.pose.pose.position.y))
        elif topic.endswith("/local_costmap/costmap"):
            m = deserialize_message(raw, OccupancyGrid)
            i = m.info
            grids.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                          (i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height, list(m.data))))
    odom.sort()
    grids.sort(key=lambda g: g[0])
    return odom, grids


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cell", type=Path, required=True, help="칸 폴더(<장면>/bag · legs/*.json)")
    ap.add_argument("--ctl", required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    scen = next(p.name for p in a.cell.iterdir() if (p / "bag").is_dir())
    odom, grids = read_bag(a.cell / scen / "bag")
    gt = [g[0] for g in grids]
    rows = []
    for f in sorted((a.cell / "legs").glob(f"*_{a.ctl}_*.json")):
        rec = json.loads(f.read_text(encoding="utf-8"))
        if rec["controller"] != a.ctl:
            continue
        scan = [s for s in rec["scan_min"] if s[1] is not None]
        st = [s[0] for s in scan]
        for t, v, w in rec["cmd"]:
            if not rec["t_start"] <= t <= rec["t_end"]:
                continue
            i, j = bisect.bisect_right(gt, t) - 1, bisect.bisect_right(st, t) - 1
            if i < 0:
                continue
            cost, hit = critic_cost(future(odom, t), grids[i][1], None)
            rows.append([f.stem, f"{t:.3f}", f"{v:.4f}", f"{w:.4f}", "" if j < 0 else f"{scan[j][1]:.3f}",
                         "" if cost is None else f"{cost:.1f}", int(hit)])
    with open(a.out, "w", newline="", encoding="utf-8") as fh:
        wr = csv.writer(fh)
        wr.writerow(["leg", "t", "v_cmd", "w_cmd", "scan_min", "cost_along", "hit"])
        wr.writerows(rows)
    print(f"{a.out}: {len(rows)} 줄", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
