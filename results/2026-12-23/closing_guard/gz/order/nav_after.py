#!/usr/bin/env python3
"""운반 로봇 Nav2 뒤 덮어쓰기 yaml. nav_after.py <NAV_PROGRESS_S 또는 빈 값> <MPPI_REGEN 0|1|빈 값> <NAV_PLANNER 또는 빈 값> <출력>
실물 make_params.py가 같은 스위치로 바꾸는 값만 그대로 꺼낸다(A3g 블록을 더한 사본 둘의 차이).
- controller_server: 바뀐 키만(진행 검사 · MPPI 잡음). 시뮬은 깊이 덮는다
- planner_server: 바뀐 계획기 블록을 통째로(NAV_PLANNER=smac2d). 시뮬도 통째로 바꾼다
시뮬은 이 파일을 controller 블록을 더한 뒤에 덮는다(gz.launch.py transport_nav_after, 운반 로봇만).
results/2026-12-18/mppi_stuck/gz/nav_after.py에 계획기를 더한 것."""
import os
import sys
import tempfile
from pathlib import Path

import yaml

SRC = Path(os.environ.get("SRC") or Path(__file__).resolve().parents[5])
sys.path.insert(0, str(SRC / "tools/real_pode"))
from make_params import write_params  # noqa: E402


def server(data, name):
    return data[name]["ros__parameters"]


def main(argv):
    progress, regen, planner, out = argv[0], argv[1], argv[2], Path(argv[3])
    if regen not in ("", "0", "1"):
        sys.exit(f"MPPI_REGEN must be 0 or 1, got {regen!r}")
    with tempfile.TemporaryDirectory() as tmp:
        def params(**kw):
            path, _ = write_params(0.12, Path(tmp) / str(len(kw)), nav_ctl="a3g", **kw)
            return yaml.safe_load(path.read_text(encoding="utf-8"))
        base = params()
        new = params(progress_s=progress or None, mppi_regen=regen == "1", planner=planner or None)
    if {k: v for k, v in new.items() if k not in ("controller_server", "planner_server")} != {
            k: v for k, v in base.items() if k not in ("controller_server", "planner_server")}:
        sys.exit("unexpected change outside controller_server and planner_server")
    after = {}
    ctl, ctl0 = server(new, "controller_server"), server(base, "controller_server")
    for name, block in ctl.items():
        if block == ctl0.get(name):
            continue
        if not isinstance(block, dict) or not isinstance(ctl0.get(name), dict):
            sys.exit(f"unexpected change outside a controller_server block: {name}")
        after.setdefault("controller_server", {"ros__parameters": {}})["ros__parameters"][name] = {
            k: v for k, v in block.items() if ctl0[name].get(k) != v}
    pln, pln0 = server(new, "planner_server"), server(base, "planner_server")
    for name, block in pln.items():
        if block == pln0.get(name):
            continue
        if not isinstance(block, dict) or not isinstance(pln0.get(name), dict):
            sys.exit(f"unexpected change outside a planner_server block: {name}")
        after.setdefault("planner_server", {"ros__parameters": {}})["ros__parameters"][name] = block
    if not after:
        sys.exit("nothing to override: give NAV_PROGRESS_S, MPPI_REGEN=1 or NAV_PLANNER")
    out.write_text(yaml.safe_dump(after, sort_keys=True), encoding="utf-8")
    print(yaml.safe_dump(after, sort_keys=True), end="")


if __name__ == "__main__":
    main(sys.argv[1:])
