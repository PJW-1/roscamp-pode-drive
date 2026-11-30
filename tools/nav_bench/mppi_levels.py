"""MPPI 경량화 단계(L0~L4)의 nav_overrides 파일 둘을 FollowPathMPPI에서 만든다.
  python3 tools/nav_bench/mppi_levels.py   (sim/fleet_gz_sim/nav_overrides/mppi_levels_{20,10}hz.yaml을 다시 씀)
각 id는 FollowPathMPPI(RotationShim + MPPI)를 그대로 베끼고 batch_size · time_steps · model_dt만 바꾼다.
시뮬 launch는 FollowPathMPPI만 자동 등록하고 vx_max를 맞추므로 목록 전체와 vx_max를 직접 적는다.
"""
import copy
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
NAV2 = ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
OUT = ROOT / "sim" / "fleet_gz_sim" / "nav_overrides"
# 단계: (batch_size, time_steps, model_dt). 계획 2판 2절
LEVELS = {"L0": (1000, 83, 0.05), "L1": (500, 56, 0.05), "L2": (300, 40, 0.05),
          "L3": (200, 20, 0.1), "L4": (100, 15, 0.1)}
GROUPS = {20: ("L0", "L1", "L2"), 10: ("L3", "L4")}
CHANGED = ("batch_size", "time_steps", "model_dt", "vx_max")
VX_MAX = 0.12  # nav_speed.yaml


def render(hz: int) -> str:
    server = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["controller_server"][
        "ros__parameters"]
    ids = [f"FollowPathMPPI_{n}" for n in GROUPS[hz]]
    body = {"controller_frequency": float(hz),
            "controller_plugins": [*server["controller_plugins"], *ids]}
    for n, cid in zip(GROUPS[hz], ids, strict=True):
        batch, steps, dt = LEVELS[n]
        body[cid] = {**copy.deepcopy(server["FollowPathMPPI"]), "batch_size": batch,
                     "time_steps": steps, "model_dt": dt, "vx_max": VX_MAX}
    head = (f"# MPPI 경량화 단계 {', '.join(GROUPS[hz])} ({hz} Hz). tools/nav_bench/mppi_levels.py가 만든다."
            " 손으로 고치지 않는다\n")
    if hz != 20:
        head += "# controller_frequency가 서버 하나에 한 값이라 같은 서버의 RPP도 이 주기로 돈다\n"
    text = yaml.safe_dump({"controller_server": {"ros__parameters": body}}, sort_keys=False,
                          allow_unicode=True)
    return head + text


def main():
    for hz in GROUPS:
        path = OUT / f"mppi_levels_{hz}hz.yaml"
        path.write_text(render(hz), encoding="utf-8")
        print(path, file=sys.stderr)


if __name__ == "__main__":
    main()
