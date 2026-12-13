#!/usr/bin/env python3
"""C 판 칸마다, 돌고 있는 launch에서 바뀐 조건 둘과 계획기를 읽어 남긴다(README 2절).
  watch --root AS_ROOT --install INSTALL --until-pid PID   # run.sh가 사슬과 함께 띄운다
  table --root AS_ROOT                                     # 칸 조건 표(markdown)
칸은 사슬이 새로 만든 $AS_ROOT/sim/<칸> 폴더로 안다. 그 칸의 계획기(GridBased.plugin)가 칸 이름과 맞을 때만
기록한다(앞 칸 launch가 아직 내려가는 중이면 건너뛰고 다시 본다). 기록은 $AS_ROOT/conditions/<칸>.json.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import conditions as c  # noqa: E402

NS = "/pode1"
PLUGIN = {"navfn": "nav2_navfn_planner::NavfnPlanner", "smac2d": "nav2_smac_planner::SmacPlanner2D"}


def want_plugin(cell: str) -> str | None:
    for key, plugin in PLUGIN.items():
        if f"__{key}" in cell:
            return plugin
    return None


def base_amcl(install: Path) -> dict:
    f = next((install / "pode_nav_config").rglob("nav2_params.yaml"))
    return yaml.safe_load(f.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]


def ros2(*args, timeout=60) -> str | None:
    try:
        r = subprocess.run(["ros2", *args], capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    return r.stdout if r.returncode == 0 else None


class Reader:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node("c_conditions_reader")

    def amcl_up(self) -> bool:
        return ("amcl", NS) in self.node.get_node_names_and_namespaces()

    def robot_description(self, wait_s=15.0) -> str | None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        got = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        sub = self.node.create_subscription(String, f"{NS}/robot_description", lambda m: got.append(m.data), qos)
        end = time.monotonic() + wait_s
        while not got and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.2)
        self.node.destroy_subscription(sub)
        return got[0] if got else None


def record(reader: Reader, cell: str, base: dict) -> dict | None:
    out = ros2("param", "get", f"{NS}/planner_server", "GridBased.plugin", timeout=30)
    plugin = out.split(":", 1)[1].strip() if out and ":" in out else None
    if plugin != want_plugin(cell):
        return None  # 앞 칸 launch이거나 아직 뜨는 중: 다시 본다
    desc = reader.robot_description()
    dump = ros2("param", "dump", f"{NS}/amcl", timeout=60)
    if desc is None or dump is None:
        return None
    wheels = c.wheel_collisions(desc)
    wheel_ok, width, why = c.wheel_verdict(wheels)
    running = c.params_of_dump(yaml.safe_load(dump))
    amcl_ok, diff = c.amcl_verdict(running, base)
    return {"cell": cell, "time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "planner_plugin": plugin,
            "wheel_ok": wheel_ok, "wheel_width_m": width, "wheel_why": why, "wheels": wheels,
            "amcl_ok": amcl_ok, "amcl_legacy_keys": {k: running.get(k) for k in c.LEGACY_KEYS},
            "amcl_diff_from_real": diff}


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def watch(root: Path, install: Path, until_pid: int) -> int:
    sim, outdir = root / "sim", root / "conditions"
    sim.mkdir(parents=True, exist_ok=True)
    outdir.mkdir(parents=True, exist_ok=True)
    base = base_amcl(install)
    seen = {d.name for d in sim.iterdir() if d.is_dir()}
    print(f"{time.strftime('%T')} watch start, old cells {sorted(seen)}", flush=True)
    reader, current = Reader(), None
    while alive(until_pid):
        new = sorted((d for d in sim.iterdir() if d.is_dir() and d.name not in seen), key=lambda d: d.stat().st_mtime)
        for d in new:
            seen.add(d.name)
            current = d.name
            print(f"{time.strftime('%T')} new cell {current}", flush=True)
        if current and not (outdir / f"{current}.json").exists() and reader.amcl_up():
            rec = record(reader, current, base)
            if rec is not None:
                (outdir / f"{current}.json").write_text(json.dumps(rec, indent=1), encoding="utf-8")
                print(f"{time.strftime('%T')} {current}: plugin {rec['planner_plugin']} wheel_ok {rec['wheel_ok']} "
                      f"width {rec['wheel_width_m']} amcl_ok {rec['amcl_ok']} diff {sorted(rec['amcl_diff_from_real'])}",
                      flush=True)
        time.sleep(10)
    print(f"{time.strftime('%T')} watch end", flush=True)
    return 0


def table(root: Path) -> int:
    rows = ["| 칸 | 읽은 시각 | 계획기 | 바퀴 실물 폭 | 바퀴 포함 폭 m | AMCL 실물 값 | 실물 블록과 다른 AMCL 키 |",
            "|---|---|---|---|---|---|---|"]
    cells = sorted(d.name for d in (root / "sim").iterdir() if d.is_dir()) if (root / "sim").is_dir() else []
    bad = 0
    for cell in cells:
        f = root / "conditions" / f"{cell}.json"
        if not f.exists():
            rows.append(f"| {cell} | 기록 없음 | | | | | |")
            continue
        r = json.loads(f.read_text(encoding="utf-8"))
        bad += not (r["wheel_ok"] and r["amcl_ok"])
        rows.append(f"| {cell} | {r['time']} | {r['planner_plugin'].split('::')[-1]} | {'예' if r['wheel_ok'] else '아니오'} | "
                    f"{r['wheel_width_m']} | {'예' if r['amcl_ok'] else '아니오'} | {', '.join(sorted(r['amcl_diff_from_real'])) or '없음'} |")
    print("\n".join(rows))
    print(f"\n조건이 어긋난 칸: {bad}")
    return 1 if bad else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("watch", "table"))
    ap.add_argument("--root", required=True)
    ap.add_argument("--install")
    ap.add_argument("--until-pid", type=int)
    a = ap.parse_args(argv)
    root = Path(a.root).expanduser()
    if a.mode == "watch":
        return watch(root, Path(a.install).expanduser(), a.until_pid)
    return table(root)


if __name__ == "__main__":
    raise SystemExit(main())
