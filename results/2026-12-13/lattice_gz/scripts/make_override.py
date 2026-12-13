#!/usr/bin/env python3
"""D3 · D4 Lattice 칸의 시뮬 Nav2 덮어쓰기를 만든다. ROS 없이 돈다.
  python3 make_override.py           # ../overrides/a3g_lattice.yaml을 다시 쓴다
  python3 make_override.py --check   # 다시 만든 값이 저장된 파일과 같은지만 본다(다르면 1)
- controller_server: 12-12 a3g_navfn.yaml 그대로(A3g, C의 NavFn · Smac 2D 칸과 같음).
- planner_server GridBased: pode_goal_relax::GoalRelaxPlanner가 D2에서 고른 L1 Lattice(chosen_lattice.yaml)를 감싼다.
  relax_heading true, E-1 · E-2 · E-3 goal은 원래 방향(D2 g2 규칙과 같음). 시뮬은 덮어쓰기를 깊이 합치므로
  GridBased에 NavFn 키(use_astar 등)가 남는다(GoalRelax · Lattice는 읽지 않는다).
- global_costmap: D2와 같은 14점 실물 몸 다각형 + padding 0.005(Lattice 충돌 검사가 이 footprint를 쓴다).
- lattice_filepath: 이 worktree의 D2 조각 파일(WSL 경로).
"""
import argparse
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
OUT = HERE.parent / "overrides" / "a3g_lattice.yaml"
NAVFN = REPO / "results/2026-12-12/a3g_smac2d/overrides/a3g_navfn.yaml"
CHOSEN = REPO / "results/2026-12-13/lattice_headless/chosen_lattice.yaml"
PRIMS = "/mnt/c/Users/pjw/ros2camp/wt/latgz-1213/results/2026-12-13/lattice_headless/primitives/diff_r005_res001.json"
E_NODES = [0.12, 0.24, 0.38, 0.24, 0.64, 0.24]  # E-1, E-2, E-3 (x, y)
HEAD = ("# A3g + Lattice(goal relax) 시뮬 덮어쓰기. scripts/make_override.py가 12-12 a3g_navfn.yaml(controller)과\n"
        "# D2 chosen_lattice.yaml(L1)로 만든다. 고치지 말고 다시 만든다\n")


def build() -> dict:
    nav = yaml.safe_load(NAVFN.read_text(encoding="utf-8"))
    chosen = yaml.safe_load(CHOSEN.read_text(encoding="utf-8"))
    lat = dict(chosen["planner_server"]["ros__parameters"]["GridBased"])
    inner = lat.pop("plugin")
    assert inner == "nav2_smac_planner::SmacPlannerLattice", inner
    lat["lattice_filepath"] = PRIMS
    grid = {"plugin": "pode_goal_relax::GoalRelaxPlanner", "inner_plugin": inner, "relax_heading": True,
            "keep_heading_points": E_NODES, "keep_heading_radius": 0.05, **lat}
    return {"controller_server": nav["controller_server"],
            "planner_server": {"ros__parameters": {"GridBased": grid}},
            "global_costmap": chosen["global_costmap"]}


def text() -> str:
    return HEAD + yaml.safe_dump(build(), sort_keys=False, allow_unicode=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args(argv)
    if a.check:
        same = OUT.exists() and OUT.read_text(encoding="utf-8") == text()
        print(f"{OUT.name}: {'same' if same else 'DIFFERENT'}")
        return 0 if same else 1
    OUT.write_text(text(), encoding="utf-8", newline="\n")
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
