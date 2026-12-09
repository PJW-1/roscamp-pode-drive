#!/usr/bin/env python3
"""헤드리스 계획기 판의 파라미터 파일을 stdout에 낸다: python3 bench_params.py navfn|lattice_pad0|lattice_pad001

실물과 같은 nav2_params.yaml + keepout.yaml에 계획기 · 전역 몸 모양 고르기만 바꾼다.
라이다가 없으므로 global_costmap에서 obstacle_layer만 뺀다(static + keepout + inflation).
"""
import importlib.util
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PKG = REPO / "pode" / "pode_nav_config"
MAPS = REPO / "tools" / "real_pode" / "maps"
LATTICE = PKG / "params" / "lattice" / "diff_r015_res0025.json"
# 갈래: (계획기, 전역 몸 모양, padding — 비면 파일 값 0.01)
VARIANTS = {"navfn": ("navfn", "box", ""),
            "lattice_pad0": ("lattice", "poly", "0"),
            "lattice_pad001": ("lattice", "poly", "0.01")}
NODES = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server",
         "global_costmap")


def _owners():
    spec = importlib.util.spec_from_file_location("pode_nav_params", PKG / "launch" / "pode_nav_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build(variant: str, ns: str = "pode1") -> dict:
    owners = _owners()
    data = yaml.safe_load((PKG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
    owners.merge(data, yaml.safe_load((PKG / "params" / "keepout.yaml").read_text(encoding="utf-8")))
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]
    glob.pop("obstacle_layer", None)
    planner, shape, padding = VARIANTS[variant]
    owners.with_planner(data, planner, str(LATTICE))
    owners.with_global_footprint(data, shape, padding)
    data["map_server"]["ros__parameters"]["yaml_filename"] = str(MAPS / "arena_v7_a.yaml")
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(MAPS / "arena_v7_keepout.yaml")
    text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
    return {ns: yaml.safe_load(text.replace("<robot_namespace>", f"/{ns}"))}


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in VARIANTS:
        sys.exit(f"usage: bench_params.py {'|'.join(VARIANTS)}")
    yaml.safe_dump(build(sys.argv[1]), sys.stdout, sort_keys=False)
