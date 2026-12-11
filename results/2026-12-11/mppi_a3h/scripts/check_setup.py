#!/usr/bin/env python3
"""A3h 판 전 설정 확인(기준 docs/mppi_a3h_criteria_2026-12-11.md 4.1절 · 5절). Gazebo를 띄우지 않는다.
  source /opt/ros/jazzy/setup.bash && source <install>/local_setup.bash
  python3 check_setup.py --install ~/gg_build/a3h/install
확인: (1) 설치본 nav2_params.yaml이 좁은 틈 costmap(local 칸 0.0125 · 창 2 m, 전역 발자국 0.056 정사각형)인가
(2) 설치본 fleet_gz_sim에 arena_v7_a1(1 cm) 지도가 있는가 (3) 덮어쓰기 두 파일을 시뮬처럼 합친 결과:
A3h 파일은 local 팽창(기울기 · 반지름) 3.0 · 0.15 그대로, A3h2 파일은 100.0 · 0.0875(기준 3절)이고
두 파일의 A3g · A3h2 블록이 같은가(이름만 다름).
하나라도 아니면 1을 돌려 판을 시작하지 않는다.
"""
from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

import yaml

import gap_cost_table as gt  # 같은 폴더(스크립트로 돌면 sys.path[0])

REPO = Path(__file__).resolve().parents[4]
OVR = REPO / "sim" / "fleet_gz_sim" / "nav_overrides"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
# 합친 local 팽창 (기울기, 반지름): A3h 파일(A3g 그대로), A3h2 파일(gap_cost_table.design, 기준 3절)
LOCAL_INFLATION = ((3.0, 0.15), (100.0, 0.0875))
NAV2_PADDING = 0.01  # footprint_padding이 없을 때 Nav2 Jazzy Costmap2DROS 기본값


def padded(fp: list, padding: float) -> list:
    """nav2_costmap_2d padFootprint: 각 꼭짓점 x · y에 부호대로 padding을 더한다."""
    sign = lambda v: (v > 0) - (v < 0)
    return [(x + sign(x) * padding, y + sign(y) * padding) for x, y in fp]


def narrow_gap(params: dict) -> list[str]:
    """좁은 틈 costmap 조건(c9defb04)에서 어긋난 것."""
    bad = []
    loc = params["local_costmap"]["local_costmap"]["ros__parameters"]
    glo = params["global_costmap"]["global_costmap"]["ros__parameters"]
    if (loc["resolution"], loc["width"], loc["height"]) != (0.0125, 2, 2):
        bad.append(f"local resolution/width/height {loc['resolution']}/{loc['width']}/{loc['height']} (0.0125/2/2이어야)")
    fp = yaml.safe_load(glo["footprint"]) if isinstance(glo["footprint"], str) else glo["footprint"]
    if sorted(map(tuple, fp)) != sorted([(0.056, 0.056), (0.056, -0.056), (-0.056, -0.056), (-0.056, 0.056)]):
        bad.append(f"global footprint {fp} (0.056 정사각형이어야)")
    lfp = yaml.safe_load(loc["footprint"]) if isinstance(loc["footprint"], str) else loc["footprint"]
    ins = gt.footprint_radii([tuple(p) for p in lfp])[0]
    if abs(ins - 0.040) > 1e-6:
        bad.append(f"local footprint inscribed {ins:.4f} (A3h2 값의 전제 0.040, 기준 3절)")
    if loc.get("footprint_padding", NAV2_PADDING) != 0.0:
        bad.append(f"local footprint_padding {loc.get('footprint_padding', f'없음(Nav2 기본 {NAV2_PADDING})')} (0이어야, 기준 3절)")
    if loc["inflation_layer"]["cost_scaling_factor"] != 3.0 or loc["inflation_layer"]["inflation_radius"] != 0.15:
        bad.append(f"local inflation {loc['inflation_layer']} (기울기 3.0 · 반지름 0.15가 A3g 조건)")
    return bad


def inflation_covers_footprint(loc: dict) -> list[str]:
    """MPPI CostCritic은 중심 비용 < 1인 점을 발자국 검사 없이 넘기고(jazzy cost_critic.cpp score), 팽창 반지름 < 외접 반지름이면
    possible_collision_cost를 0으로 두고 오류 로그를 찍는다(findCircumscribedCost, 캐시하지 않음). 그래서 local 팽창 반지름 ≥
    외접 반지름이고 외접 거리의 비용이 1 이상이어야 몸이 닿을 수 있는 자세가 모두 발자국 검사를 받는다(기준 3절)."""
    fp = yaml.safe_load(loc["footprint"]) if isinstance(loc["footprint"], str) else loc["footprint"]
    ins, circ = gt.footprint_radii(padded([tuple(p) for p in fp], loc.get("footprint_padding", NAV2_PADDING)))
    k, r = loc["inflation_layer"]["cost_scaling_factor"], loc["inflation_layer"]["inflation_radius"]
    bad = []
    if "inflation_layer" not in loc.get("plugins", []):
        bad.append(f"local plugins {loc.get('plugins')}에 inflation_layer가 없다")
    if loc["inflation_layer"].get("enabled", True) is not True:
        bad.append(f"local inflation_layer enabled {loc['inflation_layer'].get('enabled')} (켜져 있어야)")
    if r < circ:
        bad.append(f"local inflation_radius {r} < 발자국 외접 반지름 {circ:.4f}")
    if gt.cost(circ / loc["resolution"], k, ins, r, loc["resolution"]) < 1:
        bad.append(f"외접 거리 {circ:.4f} m의 팽창 비용이 0(반지름 밖이거나 기울기 {k}가 너무 가파름)")
    return bad


def merged(base: Path, ovr: Path) -> dict:
    from fleet_gz_sim import launch_parts  # ROS launch가 있어야 한다(WSL)
    with tempfile.TemporaryDirectory() as d:
        out = launch_parts.sim_nav_params(base, Path(d) / "nav2.yaml",
                                          overrides=yaml.safe_load(ovr.read_text(encoding="utf-8")),
                                          avoidance=launch_parts.avoidance_file(), auto_mppi=False)
        return yaml.safe_load(Path(out).read_text(encoding="utf-8"))


def overrides(base: Path) -> list[str]:
    bad = []
    a, b = merged(base, OVR / "mppi_a3h.yaml"), merged(base, OVR / "mppi_a3h2.yaml")
    ia = a["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"]
    ib = b["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"]
    got = ((ia["cost_scaling_factor"], ia["inflation_radius"]), (ib["cost_scaling_factor"], ib["inflation_radius"]))
    if got != LOCAL_INFLATION:
        bad.append(f"합친 local 팽창(기울기, 반지름) A3h {got[0]} · A3h2 {got[1]} ({LOCAL_INFLATION}이어야)")
    for name, merged_params in (("A3h", a), ("A3h2", b)):
        bad += [f"{name}: {x}" for x in inflation_covers_footprint(
            merged_params["local_costmap"]["local_costmap"]["ros__parameters"])]
    if ib.get("plugin") != ia.get("plugin"):
        bad.append(f"A3h2 팽창 층 plugin {ib.get('plugin')}이 A3h {ia.get('plugin')}와 다르다")
    ca, cb = a["controller_server"]["ros__parameters"], b["controller_server"]["ros__parameters"]
    if ca.get(A3G) != cb.get(A3G + "_h2"):
        bad.append("합친 A3g 블록과 A3h2 블록이 다르다")
    for k in ("FollowPath", "FollowPathThrough", "FollowPathReverse", "FollowPathGoal"):
        if ca.get(k) != cb.get(k):
            bad.append(f"{k} 블록이 두 파일에서 다르다")
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--install", type=Path, required=True)
    a = ap.parse_args(argv)
    from fleet_gz_sim import launch_parts
    base = launch_parts.share("pode_nav_config") / "params" / "nav2_params.yaml"
    a1 = launch_parts.share("fleet_gz_sim") / "maps" / "arena_v7_a1.yaml"
    bad = [f"{p} 가 {a.install} 밖에서 왔다" for p in (base, a1)
           if not str(p.absolute()).startswith(str(a.install.absolute()))]  # symlink 설치라 resolve하지 않는다
    bad += narrow_gap(yaml.safe_load(base.read_text(encoding="utf-8")))
    if not a1.is_file():
        bad.append(f"{a1} 없음")
    bad += overrides(base)
    for b in bad:
        print("NG", b)
    print("check_setup:", "OK" if not bad else f"{len(bad)}개 어긋남, 판을 시작하지 않는다")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
