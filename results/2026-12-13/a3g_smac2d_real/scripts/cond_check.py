#!/usr/bin/env python3
"""C 판 전 조건 확인(README 2절). 12-12 check.py 뒤에 돈다. Gazebo를 띄우지 않는다. 하나라도 아니면 1.
(1) 바퀴 모양 도구(fleet_gz_sim.pode_model)가 이 작업 트리 파일이고, launch_parts.model의 wheel_shape 기본이 real이다.
(2) 설치본 one_pode.launch.py의 wheel_shape · sim_amcl 기본이 real이다(run.sh도 두 값을 적어 준다).
(3) 설치본 xacro를 펼쳐 real 바퀴로 바꾸면 바퀴마다 원통 둘, 바퀴 포함 폭 0.112 m다(conditions.wheel_verdict).
(4) sim_amcl real은 AMCL 덮어쓰기가 비어 실물 nav2_params.yaml 블록 그대로다.
"""
from __future__ import annotations

import argparse
import filecmp
import importlib.util
import inspect
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
import conditions as c  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--install", required=True)
    inst = Path(ap.parse_args(argv).install).resolve()
    bad = []
    from fleet_gz_sim import launch_parts, pode_model
    if not filecmp.cmp(REPO / "sim/fleet_gz_sim/fleet_gz_sim/pode_model.py", Path(pode_model.__file__).resolve(), shallow=False):
        bad.append(f"imported pode_model ({pode_model.__file__}) is not the work tree file (rebuild)")
    if inspect.signature(launch_parts.model).parameters["wheel_shape"].default != pode_model.REAL:
        bad.append("launch_parts.model wheel_shape default is not real")
    launch = next((inst / "fleet_gz_sim").rglob("one_pode.launch.py"), None)
    if launch is None:
        bad.append("installed one_pode.launch.py not found")
    else:
        spec = importlib.util.spec_from_file_location("one_pode_launch", launch)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        for arg in ("wheel_shape", "sim_amcl"):
            if mod.ARGS[arg][0] != "real":
                bad.append(f"one_pode {arg} default is {mod.ARGS[arg][0]!r}, not real")
    xacro = next((inst / "fleet_gz_sim").rglob("pode_sim.urdf.xacro"), None)
    r = subprocess.run(["xacro", str(xacro), "name:=pode1", "angular_accel:=20.0", "odom_hz:=30.0"],
                       capture_output=True, text=True) if xacro else None
    if r is None or r.returncode != 0:
        bad.append("xacro failed")
    else:
        ok, width, why = c.wheel_verdict(c.wheel_collisions(pode_model.real_wheels(r.stdout)))
        print(f"real wheels from the installed xacro: width {width} ({why})")
        if not ok:
            bad.append(f"real wheels are not the real width: {why}")
    if launch_parts.sim_amcl_of("real") != "real" or launch_parts.sim_amcl_of("") != "real" \
            or launch_parts.SIM_AMCL_VALUES["real"] != {}:
        bad.append("sim_amcl real does not keep the real AMCL block")
    for b in bad:
        print("FAIL", b)
    print("cond_check", "ok" if not bad else f"failed ({len(bad)})")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
