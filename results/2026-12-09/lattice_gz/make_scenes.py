#!/usr/bin/env python3
"""Lattice 2차 Gazebo 장면 셋(scenes/*.yaml)을 nav_bench 설정에서 만든다.

출발 · 도착 자세는 헤드리스 25 다리(plan_time.legs)와 같다. 컨트롤러는 RPP(FollowPathGoal) 하나,
판 수는 장면마다 5다. 나머지 판정 값(arrive_m, collision_m, blocked_window_s 등)은 nav_bench 그대로다.
  python3 make_scenes.py
"""
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "tools" / "real_pode"))
import plan_time  # noqa: E402

BASE = ROOT / "tools" / "nav_bench" / "scenarios.yaml"
# 장면 이름 -> 헤드리스 다리 이름
SCENES = {"oo_oi": "O_OUT->O_IN", "me_q2": "M_E->Q2", "oi_me": "O_IN->M_E"}
REPEATS = 5
CONTROLLER = "FollowPathGoal"


def pose(x, y, yaw):
    return {"x": x, "y": y, "yaw_deg": round(math.degrees(yaw), 2)}


def scene(base: dict, leg: dict, name: str) -> dict:
    out = dict(base)
    out["controllers"] = [CONTROLLER]
    out["repeats"] = REPEATS
    out["start"] = pose(leg["sx"], leg["sy"], leg["syaw"])
    out["goal"] = pose(leg["gx"], leg["gy"], leg["gyaw"])
    out["scenarios"] = {name: []}
    return out


def build() -> dict:
    base = yaml.safe_load(BASE.read_text(encoding="utf-8"))
    fleet_map = yaml.safe_load(plan_time.V7_MAP.read_text(encoding="utf-8"))
    legs = {leg["leg"]: leg for leg in plan_time.legs(fleet_map)}
    return {name: scene(base, legs[leg], name) for name, leg in SCENES.items()}


def main():
    out = HERE / "scenes"
    out.mkdir(exist_ok=True)
    for name, data in build().items():
        text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
        (out / f"{name}.yaml").write_text("# make_scenes.py가 만든 파일. 고치지 말고 다시 만든다\n" + text,
                                          encoding="utf-8")
        print(name, data["start"], data["goal"])


if __name__ == "__main__":
    main()
