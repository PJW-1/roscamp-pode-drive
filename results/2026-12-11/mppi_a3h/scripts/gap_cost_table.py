#!/usr/bin/env python3
"""A3h2 local 팽창 값(inflation_radius · cost_scaling_factor)을 계산하고 거리별 비용 표를 낸다(기준
docs/mppi_a3h_criteria_2026-12-11.md 3절). ROS 없이 돈다.
  python3 gap_cost_table.py            # 계산 과정과 마크다운 표

설계 원칙(사용자 12-11 19시 지시): 팀원 회피 코드 sensor_fusion_space_avoid v5.6.3의 "장애물 여유는 3 cm까지만 점수"
(점수식의 min(clearance, 0.03), 461 · 475 · 491 · 520행)를 따라, 몸 경계(inscribed)에서 3 cm 안은 비싸고 3 cm 밖은
거의 0이 되게 한다.
  cost_scaling_factor = ceil(ln(1 / 0.05) / 0.03) = ceil(99.86) = 100   (3 cm에서 비용이 경계 값의 5 % 아래, e^-3 = 0.0498.
                                                                         "5 %"는 이 기준에서 정한 "거의 0"의 정의)
  inflation_radius = ceil(외접 반지름 / 칸) · 칸 = ceil(0.08453 / 0.0125) · 0.0125 = 0.0875(7칸)
    (19시 첫 설계는 inscribed + 0.03 = 0.07이었다. 외접 반지름 0.0845보다 작아 CostCritic이 중심 비용 0인 점을 발자국 검사 없이
     넘겨 뒤 모서리 충돌을 놓칠 수 있어 12-11 19:4x 창 3 결정으로 바꿈. 외접 거리의 비용은 int(252 · e^(-100 · 0.04453)) = 2 ≥ 1)

Nav2 Jazzy InflationLayer(1.3.13)와 같은 식이다:
  computeCost(칸 거리 n): n = 0 → 254, n · 칸 ≤ inscribed → 253, 그 밖 → (253 - 1) · exp(-k · (n · 칸 - inscribed))를
  unsigned char로 자름(/opt/ros/jazzy/include/nav2_costmap_2d/nav2_costmap_2d/inflation_layer.hpp 150 ~ 163행).
  칸 거리 n은 장애물 칸과 그 칸의 칸 좌표 차 (i, j)의 hypot(i, j)(inflation_layer.cpp computeCaches의 cached_distances_).
  팽창하는 칸은 n ≤ cell_inflation_radius = ceil(inflation_radius / 칸)(costmap_2d.cpp cellDistance, inflation_layer.cpp
  enqueue의 `distance > cell_inflation_radius_`면 return)이고 그 밖은 0이다.
inscribed는 local 다각형 발자국에서 회전 중심까지 가장 가까운 변(앞 변 x 0.040)이다. 회전 반지름(0.0845 m)은 MPPI CostCritic이
발자국 검사를 시작하는 비용(possible_collision_cost)을 정한다: inflation_radius < 회전 반지름이면 0이고 그때는 비용 1 이상인
모든 점에서 발자국 검사, 아니면 회전 반지름의 computeCost(cost_critic.cpp findCircumscribedCost, cost_critic.hpp inCollision).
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
BAND = 0.03  # 출처의 min(clearance, 0.03)
DROP = 0.05  # 경계에서 BAND만큼 나가면 비용이 경계 값의 이 비율 아래("거의 0")
# (이름, 기울기 k, inflation_radius)
A3G = ("A3g", 3.0, 0.15)
A3H2_OLD = ("A3h2 옛 값", 15.0, 0.15)
A3H2_FIRST = ("A3h2 19시 첫 설계", 100.0, 0.07)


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


def cell_radius(radius: float, res: float = RES) -> int:
    """Costmap2D::cellDistance: ceil(거리 / 칸)."""
    return math.ceil(round(radius / res, 9))


def design(circ: float, res: float = RES) -> tuple[float, float]:
    """(inflation_radius, cost_scaling_factor). 반지름은 외접 반지름을 칸 단위로 올린 값(몸이 닿을 수 있는 자세는 모두 비용 ≥ 1이라
    CostCritic이 발자국 검사를 한다), 기울기는 정수로 올려 "BAND에서 DROP 아래"를 지킨다."""
    return round(math.ceil(round(circ / res, 9)) * res, 6), float(math.ceil(math.log(1 / DROP) / BAND))


def cost(cells: float, k: float, inscribed: float, radius: float, res: float = RES) -> int:
    """칸 거리 cells(칸 단위, 소수 허용)에 놓인 칸의 비용."""
    d = cells * res
    if cells == 0:
        return 254
    if cells > cell_radius(radius, res) + 1e-9:
        return 0
    if d <= inscribed + 1e-12:
        return 253
    return int(252 * math.exp(-k * (d - inscribed)))


def occ(c: int) -> int:
    """Costmap2DPublisher 변환표."""
    if c == 0:
        return 0
    if c >= 253:
        return 99 if c == 253 else 100
    return 1 + 97 * (c - 1) // 251


def possible_collision_cost(k, inscribed, circ, radius, res=RES):
    """CostCritic findCircumscribedCost: inflation_radius < 회전 반지름이면 0, 아니면 computeCost(회전 반지름 / 칸)."""
    return 0 if radius < circ else cost(circ / res, k, inscribed, radius, res)


def center_cells(gap=GAP, res=RES):
    """틈 가운데 칸에서 가까운 장애물 칸까지의 칸 거리 후보. 라이다 점이 떨어진 칸의 중심은 면에서 ±칸/2 안이라
    면 사이 0.19 m는 칸 중심 사이 14 ~ 16칸이 되고, 가운데 칸은 가까운 쪽에서 7칸 또는 8칸이다."""
    half = gap / 2 / res
    return sorted({math.floor(half), math.ceil(half)})


def grid_offsets(inscribed, upto=0.05, res=RES, span=10):
    """실제 칸 중심이 놓이는 경계 밖 거리: (경계에서 거리 m, 칸 거리, (i, j)) 목록, 0 ≤ 거리 ≤ upto."""
    seen = {}
    for i in range(span):
        for j in range(i + 1):
            n = math.hypot(i, j)
            x = n * res - inscribed
            if -1e-12 <= x <= upto + 1e-12:
                seen.setdefault(round(n, 9), (x, n, (i, j)))
    return sorted(seen.values())


def candidates(circ):
    r, k = design(circ)
    return [A3G, A3H2_OLD, A3H2_FIRST, ("A3h2 새 값", k, r)]


def main():
    pts, base_radius = local_footprint()
    ins, circ = footprint_radii(pts)
    r, k = design(circ)
    cands = candidates(circ)
    print(f"local 발자국: inscribed {ins:.4f} m, 회전 반지름 {circ:.4f} m, 칸 {RES} m, nav2_params 반지름 {base_radius} m\n")
    print(f"inflation_radius = ceil({circ:.5f} / {RES}) · {RES} = {r} m → 팽창 칸 거리 ≤ {cell_radius(r)}칸"
          f"(경계 밖 {r - ins:.4f} m), 외접 거리 비용 {possible_collision_cost(k, ins, circ, r)}")
    print(f"cost_scaling_factor = ceil(ln(1 / {DROP}) / {BAND}) = ceil({math.log(1 / DROP) / BAND:.2f}) = {k:g}"
          f" → 경계 밖 {BAND} m에서 exp(-{k:g} · {BAND}) = {math.exp(-k * BAND):.4f}\n")
    head = " | ".join(f"{n} (k {kk:g}, r {rr})" for n, kk, rr in cands)
    print("표 A. 몸 경계(inscribed)에서 거리별 비용(그 거리에 칸 중심이 있다고 칠 때, 팽창 끝은 칸 거리로 자름)\n")
    print(f"| 경계에서 (cm) | 중심에서 (m) | {head} |")
    print("|---|---|" + "---|" * len(cands))
    for s in range(0, 21):
        x = s * 0.0025
        d = ins + x
        cs = " | ".join(str(cost(d / RES, kk, ins, rr)) for _, kk, rr in cands)
        print(f"| {x * 100:.2f} | {d:.4f} | {cs} |")
    print("\n표 B. 실제 칸 중심이 놓이는 거리(장애물 칸에서 칸 좌표 차 (i, j), 칸 거리 hypot(i, j))\n")
    print(f"| 경계에서 (cm) | (i, j) | 칸 거리 | {head} | 새 값 OccupancyGrid |")
    print("|---|---|---|" + "---|" * len(cands) + "---|")
    for x, n, ij in grid_offsets(ins):
        cs = [cost(n, kk, ins, rr) for _, kk, rr in cands]
        print(f"| {x * 100:.2f} | {ij[0]}, {ij[1]} | {n:.3f} | {' | '.join(map(str, cs))} | {occ(cs[-1])} |")
    print("\n표 C. 다른 자리\n")
    print(f"| 자리 | {head} |")
    print("|---|" + "---|" * len(cands))
    c7, c8 = center_cells()
    print("| 19 cm 틈 가운데 칸(7칸 · 8칸) | " + " | ".join(
        f"{cost(c7, kk, ins, rr)} · {cost(c8, kk, ins, rr)}" for _, kk, rr in cands) + " |")
    print("| CostCritic 발자국 검사 시작 비용(possible_collision_cost) | " + " | ".join(
        str(possible_collision_cost(kk, ins, circ, rr)) for _, kk, rr in cands) + " |")
    print("| 중심에서 0.056 m(몸 옆면)의 장애물 칸 | " + " | ".join(
        str(cost(HALF_WIDTH / RES, kk, ins, rr)) for _, kk, rr in cands) + " |")
    print("| 팽창이 끝나는 칸 거리 | " + " | ".join(f"{cell_radius(rr)}칸 ({cell_radius(rr) * RES:.4f} m)"
                                          for _, kk, rr in cands) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
