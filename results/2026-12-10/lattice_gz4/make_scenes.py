#!/usr/bin/env python3
"""Lattice 4차 Gazebo 장면(scenes/*.yaml)을 nav_bench 설정에서 만든다.

판정 장면 넷: 2차 장면 셋(O_OUT→O_IN, M_E→Q2, O_IN→M_E)과 옆면 카트 장면(E-3→Q2, 카트를 남쪽 진열대(서)
아래 면에 붙임). 참고 장면 하나(판정 안 함): 3차 카트 장면(통로 0.1765 m)을 local costmap 기록과 함께 다시 돈다.
출발 · 도착 자세는 헤드리스 25 다리(plan_time.legs)와 같다. 컨트롤러는 RPP(FollowPathGoal) 하나, 판 수는 장면마다 5다.
모든 장면에서 길 유지 기록(record_kept)을 켠다. 나머지 판정 값은 nav_bench 그대로다.
카트는 Gazebo 물체로만 놓는다. 계획기 · costmap 설정에는 카트 크기를 넣지 않는다(라이다로만 본다).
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
# 장면 이름 -> (헤드리스 다리 이름, 놓을 장애물)
SCENES = {"oo_oi": ("O_OUT->O_IN", []), "me_q2": ("M_E->Q2", []), "oi_me": ("O_IN->M_E", []),
          "e3q2_cart_side": ("E-3->Q2", ["side_cart"]),
          "e3q2_cart_aisle": ("E-3->Q2", ["demo_cart"])}  # 참고(판정 안 함): 3차 카트 장면
REFERENCE = ("e3q2_cart_aisle",)
# 참고 장면은 local costmap(칸 값)과 그때의 몸 다각형을 함께 기록한다(3차 멈춤이 2.5 cm 칸 때문인지 보려고)
RECORD_COSTMAP = {"costmap": "local_costmap/costmap", "footprint": "local_costmap/published_footprint"}
REPEATS = 5
CONTROLLER = "FollowPathGoal"
# 시연 카트(가로 0.12 · 세로 0.10 · 높이 0.25 m, x가 긴 쪽, 서 있음). 남쪽 진열대(서) (0.704, 0.364)-(1.014, 0.404)
# 아래, 줄 12 자리. 카트 x 0.80 ~ 0.92, y 0.0875 ~ 0.1875:
#   진열대 아래 면 y 0.364까지 0.1765 m 통로(몸 폭 0.112, 몸 중심이 지날 수 있는 띠 y 0.2435 ~ 0.308)
#   아래 벽(y 0)까지 0.0875 m(몸 폭보다 좁아 못 지남)
# 곧은 선 E-3 (0.64, 0.24) -> Q2 (1.66, 0.15)는 x 0.86에서 y 약 0.221이라 몸 아래 끝이 카트에 걸린다.
# 그래서 이 통로로 지나거나 진열대 북쪽(가운데 통로)으로 돌아가야 한다
DEMO_CART = {"shape": "box", "size": [0.12, 0.10, 0.25], "path": [[0.86, 0.1375]], "speed": 0.0}
# 4차 판정 카트(사용자 12-10, 실물 A3 판에 고른 자리와 같음): 0.12 m 면을 동서로, 남쪽 진열대(서) 아래 면
# (y 0.364)에 붙임. x 0.799 ~ 0.919, y 0.264 ~ 0.364(가운데 0.859, 0.314). 남쪽 벽(y 0)까지 틈 0.264 m.
# 시연에서는 장애물을 통로 옆면에 붙인다(사용자). 3차 카트(벽에서 8.75 cm 띄움)는 시연 조건과 달라 판정에서 뺐다
SIDE_CART = {"shape": "box", "size": [0.12, 0.10, 0.25], "path": [[0.859, 0.314]], "speed": 0.0}


def pose(x, y, yaw):
    return {"x": x, "y": y, "yaw_deg": round(math.degrees(yaw), 2)}


def scene(base: dict, leg: dict, name: str, obstacles: list) -> dict:
    out = dict(base)
    out["controllers"] = [CONTROLLER]
    out["repeats"] = REPEATS
    out["start"] = pose(leg["sx"], leg["sy"], leg["syaw"])
    out["goal"] = pose(leg["gx"], leg["gy"], leg["gyaw"])
    out["record_kept"] = True
    out["movers"] = dict(base["movers"], demo_cart=DEMO_CART, side_cart=SIDE_CART)
    if obstacles:
        out["static_always"] = True  # 서 있는 카트는 판 사이에도 치우지 않는다
    if name in REFERENCE:
        out["record_costmap"] = dict(RECORD_COSTMAP)
    out["scenarios"] = {name: list(obstacles)}
    return out


def build() -> dict:
    base = yaml.safe_load(BASE.read_text(encoding="utf-8"))
    fleet_map = yaml.safe_load(plan_time.V7_MAP.read_text(encoding="utf-8"))
    legs = {leg["leg"]: leg for leg in plan_time.legs(fleet_map)}
    return {name: scene(base, legs[leg], name, obs) for name, (leg, obs) in SCENES.items()}


def main():
    out = HERE / "scenes"
    out.mkdir(exist_ok=True)
    for name, data in build().items():
        text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
        (out / f"{name}.yaml").write_text("# make_scenes.py가 만든 파일. 고치지 말고 다시 만든다\n" + text,
                                          encoding="utf-8")
        print(name, data["start"], data["goal"], data["scenarios"][name])


if __name__ == "__main__":
    main()
