#!/usr/bin/env python3
"""D2 헤드리스 판의 파라미터 파일을 stdout에 낸다: python3 bench_params.py <갈래> [지도 yaml]

갈래는 README 1.1(판 전 고정). 지도를 주지 않으면 arena_v7_a1(1 cm).
results/2026-12-11/narrow_gap_costmap/headless/bench_params.py(new 갈래)를 옮겨 Lattice 갈래를 더했다.
라이다가 없으므로 global_costmap에서 obstacle_layer만 뺀다(static + keepout + inflation).
"""
import importlib.util
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
PKG = REPO / "pode" / "pode_nav_config"
MAPS = REPO / "tools" / "real_pode" / "maps"
MAP = MAPS / "arena_v7_a1.yaml"
KEEPOUT = MAPS / "arena_v7_keepout.yaml"
LATTICE = HERE / "primitives" / "diff_r005_res001.json"
NODES = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server",
         "global_costmap")
L1 = {"plugin": "nav2_smac_planner::SmacPlannerLattice", "lattice_filepath": str(LATTICE),
      "rotation_penalty": 0.5, "analytic_expansion_max_length": 0.0,
      "allow_reverse_expansion": False, "tolerance": 0.05, "allow_unknown": True,
      "smooth_path": True}
L1_PADDING = 0.005
# 갈래: Lattice 블록(None = 파일의 NavFn 그대로), goal 방향 규칙(g0 = 원래, g2 = E-n만 원래)
VARIANTS = {"navfn": (None, "g0"),
            "L1": (L1, "g2"),
            "L1s": ({**L1, "smooth_path": False}, "g2"),
            "L1r": ({**L1, "rotation_penalty": 0.25}, "g2"),
            "L1g0": (L1, "g0")}


def _owners():
    spec = importlib.util.spec_from_file_location("pode_nav_params", PKG / "launch" / "pode_nav_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def nav2_params() -> dict:
    return yaml.safe_load((PKG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))


def local_footprint() -> str:
    return nav2_params()["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]


def build(variant: str, map_yaml: Path = MAP, ns: str = "pode1") -> dict:
    if variant not in VARIANTS:
        raise ValueError(f"variant must be one of {tuple(VARIANTS)}, got {variant!r}")
    owners = _owners()
    data = nav2_params()
    owners.merge(data, yaml.safe_load((PKG / "params" / "keepout.yaml").read_text(encoding="utf-8")))
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]
    glob.pop("obstacle_layer", None)
    block, _ = VARIANTS[variant]
    if block is not None:
        # 파일의 NavFn 키(use_astar 등)가 남지 않게 블록을 통째로 바꾼다
        data["planner_server"]["ros__parameters"]["GridBased"] = dict(block)
        glob["footprint"] = data["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
        glob["footprint_padding"] = L1_PADDING
    data["map_server"]["ros__parameters"]["yaml_filename"] = str(map_yaml)
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(KEEPOUT)
    text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
    return {ns: yaml.safe_load(text.replace("<robot_namespace>", f"/{ns}"))}


def chosen_block(variant: str) -> dict:
    """chosen_lattice.yaml 내용: planner_server GridBased 블록과 global_costmap 몸 값만."""
    data = build(variant)["pode1"]
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    return {"planner_server": {"ros__parameters": {
                "GridBased": data["planner_server"]["ros__parameters"]["GridBased"]}},
            "global_costmap": {"global_costmap": {"ros__parameters": {
                "footprint": glob["footprint"], "footprint_padding": glob["footprint_padding"]}}}}


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3) or sys.argv[1] not in VARIANTS:
        sys.exit(f"usage: bench_params.py {'|'.join(VARIANTS)} [map.yaml]")
    m = Path(sys.argv[2]) if len(sys.argv) == 3 else MAP
    yaml.safe_dump(build(sys.argv[1], m), sys.stdout, sort_keys=False)
