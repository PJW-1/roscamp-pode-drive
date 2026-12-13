#!/usr/bin/env python3
"""Smac 2D Gazebo 장면(scenes/*.yaml)을 nav_bench 설정에서 만든다.

라티스 4차 장면 다섯(feat/lattice-hall-2026-12-09 2a79cfc2 results/2026-12-10/lattice_gz4/scenes)과 같은 기하다.
이번에는 다섯 모두 판정 장면이다. 출발 · 도착 자세는 4차 장면 파일 값(헤드리스 25 다리 plan_time.legs)을 그대로 적었다
(plan_time.py가 이 브랜치에 없다). 컨트롤러는 RPP(FollowPathGoal) 하나, 판 수는 장면마다 5다.
모든 장면에서 길 유지 기록(record_kept)을 켠다. 통로 카트 장면은 4차처럼 local costmap도 기록한다.
카트는 Gazebo 물체로만 놓는다. 계획기 · costmap 설정에는 카트 크기를 넣지 않는다(라이다로만 본다).
  python3 make_scenes.py
"""
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
BASE = ROOT / "tools" / "nav_bench" / "scenarios.yaml"
# 장면 이름 -> (출발, 도착, 놓을 장애물). 사슬 순서
SCENES = {
    "e3q2_cart_aisle": ((0.64, 0.24, 90.0), (1.66, 0.15, 0.0), ["demo_cart"]),
    "me_q2": ((1.645, 0.55, -87.85), (1.66, 0.15, 0.0), []),
    "e3q2_cart_side": ((0.64, 0.24, 90.0), (1.66, 0.15, 0.0), ["side_cart"]),
    "oo_oi": ((0.18, 0.62, 0.92), (0.49, 0.625, 110.0), []),
    "oi_me": ((0.49, 0.625, 110.0), (1.645, 0.55, -3.72), []),
}
# 통로 카트 장면은 local costmap(칸 값)과 그때의 몸 다각형을 함께 기록한다(4차와 같음)
RECORD_COSTMAP = {"e3q2_cart_aisle": {"costmap": "local_costmap/costmap",
                                      "footprint": "local_costmap/published_footprint"}}
REPEATS = 5
CONTROLLER = "FollowPathGoal"
# 3차 통로 카트(0.12 x 0.10 x 0.25 m): 남쪽 진열대(서) 아래 면까지 0.1765 m 통로, 벽까지 0.0875 m
DEMO_CART = {"shape": "box", "size": [0.12, 0.10, 0.25], "path": [[0.86, 0.1375]], "speed": 0.0}
# 4차 옆면 카트: 남쪽 진열대(서) 아래 면(y 0.364)에 붙임, 남쪽 벽까지 0.264 m
SIDE_CART = {"shape": "box", "size": [0.12, 0.10, 0.25], "path": [[0.859, 0.314]], "speed": 0.0}


def pose(p):
    return {"x": p[0], "y": p[1], "yaw_deg": p[2]}


def scene(base: dict, name: str) -> dict:
    start, goal, obstacles = SCENES[name]
    out = dict(base)
    out["controllers"] = [CONTROLLER]
    out["repeats"] = REPEATS
    out["start"] = pose(start)
    out["goal"] = pose(goal)
    out["record_kept"] = True
    out["movers"] = dict(base["movers"], demo_cart=DEMO_CART, side_cart=SIDE_CART)
    if obstacles:
        out["static_always"] = True  # 서 있는 카트는 판 사이에도 치우지 않는다
    if name in RECORD_COSTMAP:
        out["record_costmap"] = dict(RECORD_COSTMAP[name])
    out["scenarios"] = {name: list(obstacles)}
    return out


def build() -> dict:
    base = yaml.safe_load(BASE.read_text(encoding="utf-8"))
    return {name: scene(base, name) for name in SCENES}


def main():
    out = HERE / "scenes"
    out.mkdir(exist_ok=True)
    for name, data in build().items():
        text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
        (out / f"{name}.yaml").write_text("# make_scenes.py가 만든 파일. 고치지 말고 다시 만든다\n" + text,
                                          encoding="utf-8")
        print(name, data["start"], data["goal"], data["scenarios"][name])


if __name__ == "__main__":
    sys.exit(main())
