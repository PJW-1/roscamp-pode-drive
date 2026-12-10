#!/usr/bin/env python3
"""A3h2 local 팽창 기울기를 고른 계산표(기준 docs/mppi_a3h_criteria_2026-12-11.md 3절). ROS 없이 돈다.
  python3 gap_cost_table.py            # 마크다운 표
Nav2 Jazzy InflationLayer::computeCost와 같은 식이다(/opt/ros/jazzy/include/nav2_costmap_2d/inflation_layer.hpp 150 ~ 161행):
  거리 0 → 254, 거리 ≤ inscribed → 253, 그 밖 → (253 - 1) · exp(-k · (거리 - inscribed))를 unsigned char로 자름.
거리는 장애물 칸 중심과 그 칸 중심 사이의 칸 거리 × 칸 크기다. inflation_radius 밖(칸 거리 > ceil(r / 칸))은 0이다.
inscribed는 local 다각형 발자국에서 회전 중심까지 가장 가까운 변(앞 변 x 0.040)이다. 회전 반지름(0.0845 m)은 MPPI CostCritic이
발자국 검사를 시작하는 비용(possible_collision_cost, 그 반지름에서의 비용)에 쓰인다.
OccupancyGrid 값(pode_fsm · keeper가 읽음)은 Costmap2DPublisher 변환표: 0 → 0, 1 ~ 252 → 1 + 97 · (c - 1) // 251, 253 → 99, 254 → 100.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
NAV2 = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
RES = 0.0125  # 좁은 틈 costmap의 local 칸(c9defb04)
GAP = 0.19  # 12-10 실물 장애물과 벽 사이 틈
HALF_WIDTH = 0.056  # 몸 반폭
FACTORS = (3.0, 5.0, 10.0, 15.0, 20.0)
CHOSEN = 15.0


def point_seg(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def footprint_radii(points):
    """(inscribed, circumscribed): 회전 중심에서 가장 가까운 변, 가장 먼 꼭짓점(nav2 calculateMinAndMaxDistances와 같음)."""
    o = (0.0, 0.0)
    ins = min(point_seg(o, a, b) for a, b in zip(points, points[1:] + points[:1], strict=True))
    return ins, max(math.hypot(*p) for p in points)


def local_footprint():
    p = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]
    return [tuple(x) for x in yaml.safe_load(p["footprint"])], p["inflation_layer"]["inflation_radius"]


def cost(cells: float, k: float, inscribed: float, radius: float, res: float = RES) -> int:
    d = cells * res
    if cells == 0:
        return 254
    if cells > math.ceil(round(radius / res, 9)):
        return 0
    if d <= inscribed:
        return 253
    return int(252 * math.exp(-k * (d - inscribed)))


def occ(c: int) -> int:
    """Costmap2DPublisher 변환표."""
    if c == 0:
        return 0
    if c >= 253:
        return 99 if c == 253 else 100
    return 1 + 97 * (c - 1) // 251


def center_cells(gap=GAP, res=RES):
    """틈 가운데 칸에서 가까운 장애물 칸까지의 칸 거리 후보. 라이다 점이 떨어진 칸의 중심은 면에서 ±칸/2 안이라
    면 사이 0.19 m는 칸 중심 사이 14 ~ 16칸이 되고, 가운데 칸은 가까운 쪽에서 7칸 또는 8칸이다."""
    half = gap / 2 / res
    return sorted({math.floor(half), math.ceil(half)})


def rows(inscribed, circ, radius):
    out = []
    for k in FACTORS:
        c7, c8 = (cost(n, k, inscribed, radius) for n in center_cells())
        out.append({"k": k, "gap7": c7, "gap8": c8, "occ7": occ(c7), "occ8": occ(c8),
                    "at_circ": cost(circ / RES, k, inscribed, radius),
                    "body_edge": cost(HALF_WIDTH / RES, k, inscribed, radius),
                    "at_r": cost(radius / RES, k, inscribed, radius),
                    "inscribed_cells": cost(math.floor(inscribed / RES), k, inscribed, radius)})
    return out


def main():
    pts, radius = local_footprint()
    ins, circ = footprint_radii(pts)
    print(f"local 발자국: inscribed {ins:.4f} m, 회전 반지름 {circ:.4f} m, inflation_radius {radius} m, 칸 {RES} m, "
          f"틈 {GAP} m(가운데 칸은 가까운 장애물 칸에서 {center_cells()} 칸)\n")
    print("| 기울기 k | 틈 가운데 칸 비용(7칸 · 8칸) | 같은 칸 OccupancyGrid 값 | 몸 반폭 0.056 m 거리 비용 | "
          "회전 반지름 0.0845 m 비용(CostCritic 발자국 검사 시작) | 0.15 m(반지름 끝) 비용 | inscribed 안 칸 |")
    print("|---|---|---|---|---|---|---|")
    for r in rows(ins, circ, radius):
        mark = " (A3h2)" if r["k"] == CHOSEN else (" (지금)" if r["k"] == 3.0 else "")
        print(f"| {r['k']:g}{mark} | {r['gap7']} · {r['gap8']} | {r['occ7']} · {r['occ8']} | {r['body_edge']} | "
              f"{r['at_circ']} | {r['at_r']} | {r['inscribed_cells']} (→ {occ(r['inscribed_cells'])}) |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
