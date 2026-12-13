#!/usr/bin/env python3
"""D3 · D4 Lattice 판 전 확인(README 2절). Gazebo를 띄우지 않는다. 하나라도 아니면 1.
  python3 d_check.py --install ~/gg_build/latgz/install
(1) pode_goal_relax가 그 설치본에서 오고, 플러그인 설명에 GoalRelaxPlanner가 있으며, 시험용 가짜 플러그인이
    깔려 있지 않다(BUILD_TESTING OFF 빌드).
(2) overrides/a3g_lattice.yaml이 make_override.py로 다시 만든 것과 같다.
(3) 설치본 nav2_params.yaml에 덮어쓰기를 시뮬처럼 깊이 합치면: GridBased가 GoalRelaxPlanner, 안쪽이
    SmacPlannerLattice, relax_heading true, keep_heading_points가 E-1 ~ E-3, lattice_filepath 파일이 있고,
    A3g 블록이 12-12 NavFn 칸(= C의 NavFn 칸)과 같고, 전역 costmap footprint가 14점 다각형이다.
(4) 조각 파일이 diff · 회전 반경 0.05 · 해상도 0.01(판의 전역 지도 a1 = 1 cm) · 16방향이다.
(3)과 (4)의 값은 README 1절 값을 이 파일에 따로 적어 비교한다(생성기와 D2 원본이 함께 바뀌어도 잡음).
12-12 check.py(설치본 · 모델 · 장면)와 C의 cond_check.py(바퀴 · AMCL 기본값)는 run.sh check가 먼저 돌린다.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "results/2026-12-12/a3g_smac2d/scripts"))
import make_override as mo  # noqa: E402
from check import merge  # noqa: E402

A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
# README 1절에 적은 값(생성기와 D2 원본이 함께 바뀌어도 잡도록 따로 적어 둔다)
WANT_GRID = {"plugin": "pode_goal_relax::GoalRelaxPlanner", "inner_plugin": "nav2_smac_planner::SmacPlannerLattice",
             "relax_heading": True, "keep_heading_points": [0.12, 0.24, 0.38, 0.24, 0.64, 0.24],
             "keep_heading_radius": 0.05, "rotation_penalty": 0.5, "analytic_expansion_max_length": 0.0,
             "allow_reverse_expansion": False, "tolerance": 0.05, "allow_unknown": True, "smooth_path": True}
WANT_FP = [[0.040, 0.021], [0.036, 0.031], [0.029, 0.056], [-0.029, 0.056], [-0.049, 0.049], [-0.071, 0.042],
           [-0.076, 0.037], [-0.076, -0.037], [-0.071, -0.042], [-0.049, -0.049], [-0.029, -0.056], [0.029, -0.056],
           [0.036, -0.031], [0.040, -0.021]]
WANT_PRIMS = {"motion_model": "diff", "turning_radius": 0.05, "grid_resolution": 0.01, "num_of_headings": 16}


def same(a, b) -> bool:
    """값과 자료형이 모두 같은지(True == 1, 0.0 == 0을 같다고 보지 않음: ROS 파라미터 자료형이 달라짐)."""
    if isinstance(b, list):
        return isinstance(a, list) and len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    return type(a) is type(b) and a == b


def prefix(pkg: str) -> str:
    r = subprocess.run(["ros2", "pkg", "prefix", pkg], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else ""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--install", required=True)
    a = ap.parse_args(argv)
    inst = Path(a.install).resolve()
    bad = []
    if prefix("pode_goal_relax") != str(inst / "pode_goal_relax"):
        bad.append(f"pode_goal_relax comes from '{prefix('pode_goal_relax')}', not {inst / 'pode_goal_relax'}")
    xml = list((inst / "pode_goal_relax").rglob("goal_relax_plugin.xml"))
    if not xml or "pode_goal_relax::GoalRelaxPlanner" not in xml[0].read_text(encoding="utf-8"):
        bad.append("goal_relax_plugin.xml with GoalRelaxPlanner is not installed")
    fakes = [p for p in (inst / "pode_goal_relax").rglob("*") if "fake" in p.name.lower()]
    if fakes:
        bad.append(f"test plugin installed (build with BUILD_TESTING=OFF): {fakes[0]}")
    if mo.main(["--check"]) != 0:
        bad.append("overrides/a3g_lattice.yaml differs from make_override.py")
    ovr = yaml.safe_load(mo.OUT.read_text(encoding="utf-8"))
    base = next((inst / "pode_nav_config").rglob("nav2_params.yaml"))
    merged = merge(yaml.safe_load(base.read_text(encoding="utf-8")), ovr)
    g = merged["planner_server"]["ros__parameters"]["GridBased"]
    for k, v in WANT_GRID.items():
        if not same(g.get(k), v):
            bad.append(f"merged GridBased.{k} is {g.get(k)!r}, not {v!r}")
    prims = Path(g.get("lattice_filepath", ""))
    if not prims.is_file():
        bad.append(f"lattice_filepath {prims} is not a file")
    else:
        meta = json.loads(prims.read_text(encoding="utf-8"))["lattice_metadata"]
        for k, v in WANT_PRIMS.items():
            if not same(meta.get(k), v):
                bad.append(f"primitive {k} is {meta.get(k)!r}, not {v!r}")
    nav = merge(yaml.safe_load(base.read_text(encoding="utf-8")),
                yaml.safe_load(mo.NAVFN.read_text(encoding="utf-8")))
    ctl, ctl_nav = merged["controller_server"]["ros__parameters"], nav["controller_server"]["ros__parameters"]
    if ctl["controller_plugins"][-1] != A3G or ctl[A3G] != ctl_nav[A3G]:
        bad.append("A3g block differs from the 12-12 NavFn cell")
    gc = merged["global_costmap"]["global_costmap"]["ros__parameters"]
    fp = yaml.safe_load(gc.get("footprint", "[]"))
    if not same(fp, WANT_FP):
        bad.append(f"global footprint {fp} is not the 14-point body polygon of README 1")
    if not same(gc.get("footprint_padding"), 0.005):
        bad.append(f"global footprint_padding is {gc.get('footprint_padding')!r}, not 0.005")
    for b in bad:
        print("BAD", b)
    print("d_check ok" if not bad else f"d_check failed ({len(bad)})")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
