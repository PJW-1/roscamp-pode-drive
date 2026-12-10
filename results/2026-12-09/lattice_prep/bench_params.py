#!/usr/bin/env python3
"""헤드리스 계획기 판의 파라미터 파일을 stdout에 낸다: python3 bench_params.py <갈래>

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
# 반지름 0.05 m 조각(같은 생성 도구). 12-10부터 패키지 사본을 쓴다. 진단 사본 diag_r005/와
# 조각은 같고 생성 날짜 한 줄만 다르다(test_tools.py가 확인)
LATTICE_R005 = PKG / "params" / "lattice" / "diff_r005_res0025.json"
# 해석적 확장 끄기: Smac에 끄는 값이 없어 최대 길이를 0으로 둔다(거리 > 0이면 시도하지 않음)
NO_AE = {"analytic_expansion_max_length": 0.0}
# 갈래: (계획기, 전역 몸 모양, padding — 비면 파일 값 0.01, 조각 파일, Lattice에 더 줄 값)
VARIANTS = {"navfn": ("navfn", "box", "", LATTICE, {})}
for _pad, _tag in (("0", "pad0"), ("0.01", "pad001")):
    VARIANTS[f"lattice_{_tag}"] = ("lattice", "poly", _pad, LATTICE, {})
    VARIANTS[f"lattice_r005_{_tag}"] = ("lattice", "poly", _pad, LATTICE_R005, {})
    VARIANTS[f"lattice_noae_{_tag}"] = ("lattice", "poly", _pad, LATTICE, NO_AE)
    VARIANTS[f"lattice_r005_noae_{_tag}"] = ("lattice", "poly", _pad, LATTICE_R005, NO_AE)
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
    planner, shape, padding, lattice, extra = VARIANTS[variant]
    owners.with_planner(data, planner, str(lattice))
    data["planner_server"]["ros__parameters"][owners.PLANNER_ID].update(extra)
    owners.with_global_footprint(data, shape, padding)
    data["map_server"]["ros__parameters"]["yaml_filename"] = str(MAPS / "arena_v7_a.yaml")
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(MAPS / "arena_v7_keepout.yaml")
    text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
    return {ns: yaml.safe_load(text.replace("<robot_namespace>", f"/{ns}"))}


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in VARIANTS:
        sys.exit(f"usage: bench_params.py {'|'.join(VARIANTS)}")
    yaml.safe_dump(build(sys.argv[1]), sys.stdout, sort_keys=False)
