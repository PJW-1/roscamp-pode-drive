#!/usr/bin/env python3
"""C 판 칸마다, 돌고 있는 launch에서 바뀐 조건 둘과 계획기를 읽어 남긴다(README 2.2).
  watch --root AS_ROOT --install INSTALL --until-pid PID   # run.sh가 사슬과 함께 띄운다
  table --root AS_ROOT                                     # 칸 조건 표(markdown). 어긋난 칸이 있으면 끝 코드 1
- 지금 도는 launch는 칸 기록 $AS_ROOT/sim/<칸>/runs.txt의 마지막 "<장면> start <시각>" 줄로 안다(판 하나 = 칸 이름 + 시작
  시각). 같은 이름으로 다시 만든 칸도 시작 시각이 달라 새 판으로 본다.
- 읽기는 그 launch가 뜬 동안에만 한다: 시작 뒤 READ_WINDOW_S 안이고, 그 장면의 "end" 줄이 없고, /pode1/amcl이
  active일 때. 사슬의 칸 앞 확인(precheck_home.sh: 도메인에 노드가 하나라도 보이면 멈춤)과 겹치지 않도록, 늘 떠 있는
  ROS 노드는 만들지 않고 짧은 ros2 CLI 호출만 쓴다.
- 계획기 · 바퀴 · AMCL을 읽은 앞뒤로 같은 판인지(마지막 start 줄이 같고 end가 없음)와 계획기 값이 같은지 다시 본다.
  다르면 버리고 다시 읽는다. 판마다 세 번까지 해 보고 못 읽으면 read_error로 남긴다.
기록: $AS_ROOT/conditions/<칸>.json(같은 칸의 앞 판 기록은 <칸>.json.prev_<시각>으로 옮김).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import conditions as c  # noqa: E402

NS = "/pode1"
PLUGIN = {"navfn": "nav2_navfn_planner::NavfnPlanner", "smac2d": "nav2_smac_planner::SmacPlanner2D"}
READ_WINDOW_S = 240.0  # 칸은 5판이라 몇 분 넘게 돈다. 이 안에 읽으면 다음 칸의 앞 확인과 겹치지 않는다
TRIES = 3
START = re.compile(r"^(\S+) start (\S+)")


def want_plugin(cell: str) -> str | None:
    for key, plugin in PLUGIN.items():
        if f"__{key}" in cell:
            return plugin
    return None


def base_amcl(install: Path) -> dict:
    f = next((install / "pode_nav_config").rglob("nav2_params.yaml"))
    return yaml.safe_load(f.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]


def ros2(*args, timeout=20) -> str | None:
    try:
        r = subprocess.run(["ros2", *args], capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    return r.stdout if r.returncode == 0 else None


def current_attempt(sim: Path) -> tuple[str, str, float, bool] | None:
    """(칸, 시작 시각 글, 시작 epoch, end 줄 있음): runs.txt의 start 줄 가운데 가장 늦은 판."""
    best = None
    for runs in sim.glob("*/runs.txt"):
        lines = runs.read_text(encoding="utf-8", errors="replace").splitlines()
        for i, line in enumerate(lines):
            m = START.match(line)
            if not m:
                continue
            try:
                t = datetime.fromisoformat(m.group(2)).timestamp()
            except ValueError:
                continue
            ended = any(x.startswith(f"{m.group(1)} end ") for x in lines[i + 1:])
            if best is None or t > best[2]:
                best = (runs.parent.name, m.group(2), t, ended)
    return best


def plugin_now() -> str | None:
    out = ros2("param", "get", "--no-daemon", f"{NS}/planner_server", "GridBased.plugin")
    return out.split(":", 1)[1].strip() if out and ":" in out else None


def robot_description() -> str | None:
    out = ros2("topic", "echo", "--once", "--no-daemon", "--full-length", "--qos-durability", "transient_local",
               "--qos-reliability", "reliable", f"{NS}/robot_description", "std_msgs/msg/String", timeout=30)
    if not out:
        return None
    try:
        return yaml.safe_load(out.split("\n---", 1)[0])["data"]
    except (yaml.YAMLError, KeyError, TypeError):
        return None


def read_once(cell: str, base: dict) -> dict | str:
    """같은 launch에서 읽은 기록, 아니면 못 읽은 까닭(글)."""
    want = want_plugin(cell)
    first = plugin_now()
    if first != want:
        return f"planner {first} is not {want}"
    desc = robot_description()
    dump = ros2("param", "dump", "--no-daemon", f"{NS}/amcl", timeout=30)
    if desc is None or dump is None:
        return "robot_description or amcl dump missing"
    if plugin_now() != first:
        return "planner changed while reading"
    wheels = c.wheel_collisions(desc)
    wheel_ok, width, why = c.wheel_verdict(wheels)
    running = c.params_of_dump(yaml.safe_load(dump))
    amcl_ok, diff = c.amcl_verdict(running, base)
    return {"cell": cell, "planner_plugin": first, "wheel_ok": wheel_ok, "wheel_width_m": width, "wheel_why": why,
            "wheels": wheels, "amcl_ok": amcl_ok, "amcl_legacy_keys": {k: running.get(k) for k in c.LEGACY_KEYS},
            "amcl_diff_from_real": diff}


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def save(outdir: Path, rec: dict) -> None:
    f = outdir / f"{rec['cell']}.json"
    if f.exists():
        old = json.loads(f.read_text(encoding="utf-8"))
        if old.get("attempt_start") != rec["attempt_start"]:
            f.rename(f.with_name(f"{f.name}.prev_{time.strftime('%H%M%S')}"))
    f.write_text(json.dumps(rec, indent=1), encoding="utf-8")


def watch(root: Path, install: Path, until_pid: int) -> int:
    sim, outdir = root / "sim", root / "conditions"
    sim.mkdir(parents=True, exist_ok=True)
    outdir.mkdir(parents=True, exist_ok=True)
    base = base_amcl(install)
    tries: dict[tuple, int] = {}
    done: set[tuple] = set()
    print(f"{time.strftime('%T')} watch start", flush=True)
    while alive(until_pid):
        att = current_attempt(sim)
        if att is not None:
            cell, start, t0, ended = att
            key = (cell, start)
            fresh = not ended and time.time() - t0 <= READ_WINDOW_S
            if key not in done and fresh:
                life = ros2("lifecycle", "get", "--no-daemon", f"{NS}/amcl")
                if life and life.startswith("active"):
                    got = read_once(cell, base)
                    again = current_attempt(sim)
                    if isinstance(got, dict) and again is not None and again[:2] == (cell, start) and not again[3]:
                        got.update({"attempt_start": start, "time": time.strftime("%Y-%m-%dT%H:%M:%S%z")})
                        save(outdir, got)
                        done.add(key)
                        print(f"{time.strftime('%T')} {cell} ({start}): plugin {got['planner_plugin']} wheel_ok "
                              f"{got['wheel_ok']} width {got['wheel_width_m']} amcl_ok {got['amcl_ok']} "
                              f"diff {sorted(got['amcl_diff_from_real'])}", flush=True)
                    else:
                        tries[key] = tries.get(key, 0) + 1
                        why = got if isinstance(got, str) else "launch changed while reading"
                        print(f"{time.strftime('%T')} {cell} ({start}): try {tries[key]} failed: {why}", flush=True)
                        if tries[key] >= TRIES:
                            save(outdir, {"cell": cell, "attempt_start": start, "read_error": why,
                                          "time": time.strftime("%Y-%m-%dT%H:%M:%S%z")})
                            done.add(key)
            elif key not in done and not fresh:
                print(f"{time.strftime('%T')} {cell} ({start}): left the read window unread", flush=True)
                done.add(key)
        time.sleep(10)
    print(f"{time.strftime('%T')} watch end", flush=True)
    return 0


def table(root: Path) -> int:
    rows = ["| 칸 | 판 시작 | 계획기 | 바퀴 실물 폭 | 바퀴 포함 폭 m | AMCL 실물 값 | 실물 블록과 다른 AMCL 키 |",
            "|---|---|---|---|---|---|---|"]
    cells = sorted(d.name for d in (root / "sim").iterdir() if d.is_dir()) if (root / "sim").is_dir() else []
    bad = []
    for cell in cells:
        f = root / "conditions" / f"{cell}.json"
        r = json.loads(f.read_text(encoding="utf-8")) if f.exists() else None
        if r is None or "read_error" in r:
            rows.append(f"| {cell} | {r['attempt_start'] if r else ''} | 기록 없음"
                        f"{' (' + r['read_error'] + ')' if r else ''} | | | | |")
            continue
        if not (r["wheel_ok"] and r["amcl_ok"] and r["planner_plugin"] == want_plugin(cell)):
            bad.append(cell)
        rows.append(f"| {cell} | {r['attempt_start']} | {r['planner_plugin'].split('::')[-1]} | "
                    f"{'예' if r['wheel_ok'] else '아니오'} | {r['wheel_width_m']} | {'예' if r['amcl_ok'] else '아니오'} | "
                    f"{', '.join(sorted(r['amcl_diff_from_real'])) or '없음'} |")
    print("\n".join(rows))
    print(f"\n조건이 어긋난 칸: {', '.join(bad) or '없음'}")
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
