"""정착 칸 멈춤 자리(집 PC bag, 이 PC에 없음)를 mppi_settle README 6절 표에서 옮겨 목표 · 장애물 거리를 다시 잰다.
  python3 settle_positions.py --world <arena_v7.sdf>
- 자리와 yaw 범위는 results/2026-12-04/mppi_settle/README.md 6절 표 그대로다(yaw는 범위 가운데를 쓴다).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from e3_stall_table import body_obst, pt_obst, world_boxes, wrap  # noqa: E402

GOAL = (0.64, 0.24, math.radians(-39.5597))
# (칸, controller · 판, x, y, yaw 최소, yaw 최대, 멈춘 s, vx≈0 수/명령 수, |w| 평균) — README 6절
ROWS = [("v2 ST_oe3 to_e3", "G 5", 0.493, 0.363, -0.87, -0.69, 10.9, "145/216", 0.02),
        ("v2 ST_oe3 to_e3", "G_settle 9", 0.582, 0.317, -0.67, -0.61, 10.9, "176/217", 0.01),
        ("v1 ST_oe3 to_e3", "G 5", 0.499, 0.365, -0.88, -0.67, 10.5, "158/211", 0.02),
        ("v1 ST_oe3 to_e3", "G_settle 9", 0.566, 0.304, -0.65, -0.62, 11.1, "180/223", 0.00)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    a = ap.parse_args()
    boxes = world_boxes(a.world)
    gx, gy, gth = GOAL
    print("칸\t판\t목표 m\t앞 m\t옆 m\t몸 기준 목표 방향 rad\tyaw 오차 rad\t가운데-장애물 m\t몸-장애물 m\t가까운 장애물"
          "\tshelf_5 m\tshelf_2 m\t멈춘 s\tvx≈0\t|w|")
    for cell, run, x, y, y0, y1, s, n, w in ROWS:
        th = (y0 + y1) / 2
        cen = pt_obst(x, y, boxes, [])
        body = body_obst(x, y, th, boxes, [])
        print("\t".join(str(v) for v in (
            cell, run, round(math.hypot(gx - x, gy - y), 3),
            round(math.cos(gth) * (gx - x) + math.sin(gth) * (gy - y), 3),
            round(-math.sin(gth) * (x - gx) + math.cos(gth) * (y - gy), 3),
            round(wrap(math.atan2(gy - y, gx - x) - th), 3), round(wrap(th - gth), 3),
            round(cen[0], 3), round(body[0], 3), cen[1],
            round(pt_obst(x, y, [b for b in boxes if b[0] == "shelf_5"], [])[0], 3),
            round(pt_obst(x, y, [b for b in boxes if b[0] == "shelf_2"], [])[0], 3), s, n, w)))


if __name__ == "__main__":
    main()
