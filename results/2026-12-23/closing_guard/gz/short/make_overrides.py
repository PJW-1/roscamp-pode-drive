#!/usr/bin/env python3
"""단계 3(README 2.3) 세 칸의 nav_overrides를 만든다. 손으로 고치지 않는다.
  python3 make_overrides.py            -> cg_arms.yaml(끔 · 멈춤만 · 멈춤+비키기, 진행 검사도 감쌈)
  python3 make_overrides.py --off-only -> cg_off_only.yaml(끔 칸만, 감싸개가 없는 빌드로 도구 확인할 때)
끔 칸은 pode_nav_config/params/nav_ctl_blocks.yaml의 A3g 블록을 글자 그대로 베낀다. 멈춤 · 비키기 칸은 같은 키에서
plugin만 ClosingGuardShim으로 바꾸고 안쪽 controller(원래 plugin)와 mode를 더한다. 진행 검사는 세 칸이 한 controller_server를
함께 쓰므로 GuardProgressChecker로 한 번 감싼다(안쪽은 nav2_params.yaml의 plugin, 끔 칸에서는 감싸개가 늘 idle이라 안쪽 그대로).
"""
import copy
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
BLOCKS = ROOT / "pode" / "pode_nav_config" / "params" / "nav_ctl_blocks.yaml"
NAV2 = ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
SHIM = "pode_closing_guard::ClosingGuardShim"
GUARD_PC = "pode_closing_guard::GuardProgressChecker"
ARMS = {"off": A3G, "stop": "CG_A3g_stop", "dodge": "CG_A3g_dodge"}  # 칸 -> controller id(bench_node가 번갈아 고른다)


def render(off_only: bool) -> dict:
    block = yaml.safe_load(BLOCKS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][A3G]
    server = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]
    body = {}
    arms = {"off": ARMS["off"]} if off_only else ARMS
    body["controller_plugins"] = [*server["controller_plugins"], *arms.values()]
    body[ARMS["off"]] = copy.deepcopy(block)
    for mode in ("stop", "dodge"):
        if mode in arms:
            body[arms[mode]] = {**copy.deepcopy(block), "plugin": SHIM,
                                "closing_guard_inner_controller": block["plugin"],
                                "closing_guard_mode": mode}
    if not off_only:
        inner = server["progress_checker"]["plugin"]
        body["progress_checker"] = {"plugin": GUARD_PC, "closing_guard_inner_progress_checker": inner}
    return {"controller_server": {"ros__parameters": body}}


def main():
    off_only = "--off-only" in sys.argv[1:]
    out = HERE / ("cg_off_only.yaml" if off_only else "cg_arms.yaml")
    head = ("# 단계 3 세 칸 nav_overrides. make_overrides.py가 만든다. 손으로 고치지 않는다\n"
            f"# 칸 -> controller id: {ARMS if not off_only else {'off': ARMS['off']}}\n")
    out.write_text(head + yaml.safe_dump(render(off_only), sort_keys=False, allow_unicode=True),
                   encoding="utf-8", newline="\n")
    print(out)


if __name__ == "__main__":
    main()
