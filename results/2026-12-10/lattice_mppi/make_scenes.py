#!/usr/bin/env python3
"""MPPI A3f + 라티스 Gazebo 장면(scenes/*.yaml)을 라티스 4차 판정 장면에서 만든다.

4차 판정 장면 넷(../lattice_gz4/make_scenes.py)과 출발 · 도착 · 장애물 · 판 수 · 판정 값이 같고,
controller만 MPPI A3f(FollowPathMPPI_G_settle_A3_e_f) 하나로 바꾼다. 4차 참고 장면(e3q2_cart_aisle)은 넣지 않는다.
  python3 make_scenes.py
"""
import importlib.util
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
GZ4 = HERE.parent / "lattice_gz4"
SCENES = ("me_q2", "e3q2_cart_side", "oo_oi", "oi_me")  # 도는 순서(사용자 12-10 저녁)
CONTROLLER = "FollowPathMPPI_G_settle_A3_e_f"  # sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml(102fa341)


def _gz4():
    spec = importlib.util.spec_from_file_location("gz4_make_scenes", GZ4 / "make_scenes.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build() -> dict:
    base = _gz4().build()
    out = {}
    for name in SCENES:
        data = dict(base[name])
        data["controllers"] = [CONTROLLER]
        out[name] = data
    return out


def main():
    out = HERE / "scenes"
    out.mkdir(exist_ok=True)
    for name, data in build().items():
        text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
        (out / f"{name}.yaml").write_text("# make_scenes.py가 만든 파일. 고치지 말고 다시 만든다\n" + text,
                                          encoding="utf-8")
        print(name, data["controllers"], data["start"], data["goal"], data["scenarios"][name])


if __name__ == "__main__":
    main()
