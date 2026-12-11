#!/usr/bin/env python3
"""헤드리스 계획기 판의 파라미터 파일을 stdout에 낸다: python3 bench_params.py <old|new>

new: 이 브랜치의 nav2_params.yaml + keepout.yaml 그대로, 전역 지도 arena_v7_a1(1 cm), 전역 발자국 파일 기본(0.056 + 0.01).
old: 같은 파일에 옛 main 값만 되돌린다. 전역 지도 arena_v7_a(2.5 cm), 전역 발자국 0.06 + 0.01.
계획기는 둘 다 NavFn(파일 기본). 라이다가 없으므로 global_costmap에서 obstacle_layer만 뺀다(static + keepout + inflation).
exp/smac2d-2026-12-10 results/2026-12-10/smac2d/headless/bench_params.py를 옮겼다(갈래만 바꿈).
"""
import importlib.util
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[4]
PKG = REPO / "pode" / "pode_nav_config"
MAPS = REPO / "tools" / "real_pode" / "maps"
MAP = MAPS / "arena_v7_a1.yaml"  # 장애물까지 거리를 잴 때 쓰는 1 cm 지도(두 갈래 공통)
GLOBAL_MAP = {"new": MAPS / "arena_v7_a1.yaml", "old": MAPS / "arena_v7_a.yaml"}
OLD_FOOTPRINT = "[[0.06, 0.06], [0.06, -0.06], [-0.06, -0.06], [-0.06, 0.06]]"
KEEPOUT = MAPS / "arena_v7_keepout.yaml"
VARIANTS = ("old", "new")
NODES = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server",
         "global_costmap")


def _owners():
    spec = importlib.util.spec_from_file_location("pode_nav_params", PKG / "launch" / "pode_nav_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build(variant: str, ns: str = "pode1") -> dict:
    if variant not in VARIANTS:
        raise ValueError(f"variant must be one of {VARIANTS}, got {variant!r}")
    owners = _owners()
    data = yaml.safe_load((PKG / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
    owners.merge(data, yaml.safe_load((PKG / "params" / "keepout.yaml").read_text(encoding="utf-8")))
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]
    glob.pop("obstacle_layer", None)
    if variant == "old":
        glob["footprint"] = OLD_FOOTPRINT
    data["map_server"]["ros__parameters"]["yaml_filename"] = str(GLOBAL_MAP[variant])
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(KEEPOUT)
    text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
    return {ns: yaml.safe_load(text.replace("<robot_namespace>", f"/{ns}"))}


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in VARIANTS:
        sys.exit(f"usage: bench_params.py {'|'.join(VARIANTS)}")
    yaml.safe_dump(build(sys.argv[1]), sys.stdout, sort_keys=False)
