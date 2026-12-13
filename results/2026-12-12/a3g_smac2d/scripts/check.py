#!/usr/bin/env python3
"""A3g + NavFn / Smac 2D 판 전 설정 확인(criteria.md 3절). Gazebo를 띄우지 않는다. 하나라도 아니면 1.
  source /opt/ros/jazzy/setup.bash && source <install>/local_setup.bash
  python3 check.py --install ~/gg_build/a3gsmac/install
(1) 다섯 패키지가 그 설치본에서 오고, nav2_smac_planner가 깔려 있다.
(2) 설치본의 시뮬 launch · 모델 xacro · 응답 노드 · Nav2 설정 파일이 이 작업 트리와 같고(다시 빌드 안 한 설치본으로
    돌지 않게), 응답 노드 실행 파일(lib/fleet_gz_sim/cmd_response)이 있으며, 설치본 xacro를 angular_accel:=20
    odom_hz:=30으로 펼치면 DiffDrive에 각가속도 한계 ±20과 odom 주기 30이 들어간다(v2_chain.sh 값).
(3) 덮어쓰기 두 파일이 make_params.py로 다시 만든 것과 같고(make_overrides --check), 장면 여섯이 make_a3g_scenes로
    다시 만든 것과 같다.
(4) 설치본 nav2_params.yaml에 덮어쓰기를 시뮬처럼 합치면(launch_parts.merge): controller 목록 끝이 A3g이고,
    GridBased 플러그인이 NavFn 칸은 NavfnPlanner, Smac 2D 칸은 SmacPlanner2D이며, 두 칸의 A3g 블록이 같다.
"""
from __future__ import annotations

import argparse
import copy
import filecmp
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
import make_a3g_scenes as ms  # noqa: E402
import make_overrides as mo  # noqa: E402

PKGS = ("fleet_gz_sim", "pode_delay_comp", "pode_timing_shim", "pode_nav_config", "pode_plan_keep")
# 파이썬 모듈은 설치본에 사본이 없다(--symlink-install은 build 폴더를 거쳐 원본을 읽는다): import한 파일을 비교한다
MODULES = (("sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py", "fleet_gz_sim.launch_parts"),
           ("sim/fleet_gz_sim/fleet_gz_sim/cmd_response.py", "fleet_gz_sim.cmd_response"),
           ("sim/fleet_gz_sim/fleet_gz_sim/cmd_response_node.py", "fleet_gz_sim.cmd_response_node"))
FILES = (("sim/fleet_gz_sim/launch/one_pode.launch.py", "fleet_gz_sim"),
         ("sim/fleet_gz_sim/urdf/pode_sim.urdf.xacro", "fleet_gz_sim"),
         ("pode/pode_nav_config/launch/nav2.launch.py", "pode_nav_config"),
         ("pode/pode_nav_config/params/nav2_params.yaml", "pode_nav_config"))
PLUGIN = {"navfn": "nav2_navfn_planner::NavfnPlanner", "smac2d": "nav2_smac_planner::SmacPlanner2D"}


def merge(into: dict, extra: dict) -> dict:  # launch_parts.merge와 같다(ROS 없이 돌려고 옮김)
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(into.get(key), dict):
            merge(into[key], value)
        else:
            into[key] = value
    return into


def model_check(inst: Path) -> list:
    """설치본 xacro를 v2_chain.sh 값으로 펼쳐 DiffDrive 태그를 본다."""
    found = sorted((inst / "fleet_gz_sim").rglob("pode_sim.urdf.xacro"))
    if not found:
        return ["installed pode_sim.urdf.xacro not found"]
    r = subprocess.run(["xacro", str(found[0]), "name:=pode1", "angular_accel:=20.0", "odom_hz:=30.0"],
                       capture_output=True, text=True)
    if r.returncode != 0:
        return [f"xacro failed: {r.stderr.strip()[-300:]}"]
    want = ("<max_angular_acceleration>20.0</max_angular_acceleration>",
            "<min_angular_acceleration>-20.0</min_angular_acceleration>",
            "<odom_publish_frequency>30.0</odom_publish_frequency>")
    return [f"expanded model lacks {w}" for w in want if w not in r.stdout]


def prefix(pkg: str) -> str:
    r = subprocess.run(["ros2", "pkg", "prefix", pkg], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else ""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--install", required=True)
    a = ap.parse_args(argv)
    inst = Path(a.install).resolve()
    bad = []
    for pkg in PKGS:
        if prefix(pkg) != str(inst / pkg):
            bad.append(f"{pkg} comes from '{prefix(pkg)}', not {inst / pkg}")
    if not prefix("nav2_smac_planner"):
        bad.append("nav2_smac_planner is not installed")
    for rel, pkg in FILES:
        found = [p for p in (inst / pkg).rglob(Path(rel).name) if p.is_file()]
        if not found or not filecmp.cmp(REPO / rel, found[0], shallow=False):
            bad.append(f"installed {Path(rel).name} differs from the work tree (rebuild)")
    for rel, mod in MODULES:
        r = subprocess.run([sys.executable, "-c", f"import {mod} as m; print(m.__file__)"],
                           capture_output=True, text=True)
        used = Path(r.stdout.strip()) if r.returncode == 0 else None
        if used is None or not filecmp.cmp(REPO / rel, used.resolve(), shallow=False):
            bad.append(f"imported {mod} ({used}) is not the work tree file (rebuild)")
    exe = inst / "fleet_gz_sim" / "lib" / "fleet_gz_sim" / "cmd_response"
    if not (exe.is_file() and os.access(exe, os.X_OK)):
        bad.append("cmd_response executable is not installed")
    bad += model_check(inst)
    if mo.main(["--check"]) != 0:
        bad.append("overrides differ from make_params.py (run make_overrides.py)")
    with tempfile.TemporaryDirectory() as d:
        ms.OUT = Path(d)
        ms.main()
        for f in sorted(Path(d).glob("*.yaml")):
            if not filecmp.cmp(f, HERE.parent / "scenes" / f.name, shallow=False):
                bad.append(f"scene {f.name} differs from make_a3g_scenes.py")
    base_file = next((inst / "pode_nav_config").rglob("nav2_params.yaml"), None)
    blocks = {}
    if base_file is not None:
        base = yaml.safe_load(base_file.read_text(encoding="utf-8"))
        for p in mo.PLANNERS:
            ovr = yaml.safe_load((HERE.parent / "overrides" / f"a3g_{p}.yaml").read_text(encoding="utf-8"))
            data = merge(copy.deepcopy(base), ovr)
            ctl = data["controller_server"]["ros__parameters"]
            if ctl["controller_plugins"][-1] != mo.A3G:
                bad.append(f"{p}: controller list does not end with A3g: {ctl['controller_plugins']}")
            got = data["planner_server"]["ros__parameters"]["GridBased"]["plugin"]
            if got != PLUGIN[p]:
                bad.append(f"{p}: GridBased plugin {got}, want {PLUGIN[p]}")
            blocks[p] = ctl.get(mo.A3G)
        if blocks.get("navfn") != blocks.get("smac2d"):
            bad.append("the A3g blocks of the two settings differ")
    else:
        bad.append("installed nav2_params.yaml not found")
    for b in bad:
        print("FAIL", b)
    print("check", "ok" if not bad else f"failed ({len(bad)})")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
