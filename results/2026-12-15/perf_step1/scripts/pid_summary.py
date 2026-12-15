#!/usr/bin/env python3
"""cpu_log csv를 pid별로 센다(같은 이름의 프로세스를 가르려고).
    python3 pid_summary.py <cpu csv> <pids txt(ps -eo pid,comm,args)> [--skip 0]
- 프로세스: kind=proc 줄, 한 코어 = 100 %. pid마다 평균 · p95 · 최대.
- 보드 ×4 − pid 평균 합 = 기록기가 잡지 않은 몫(cpu_summary.py의 나머지와 같은 셈).
- p95는 cpu_summary.py와 같은 식.
"""
import argparse
import csv
import re
import statistics as st
from collections import defaultdict

# 앞에서부터 맞는 첫 규칙(launch 명령줄에는 노드 이름이 인자로 들어 있어 먼저 본다)
RULES = [
    ("bin/ros2 launch", "ros2 launch 본체"),
    ("bag record", "bag 기록(ros2 bag record)"),
    ("component_container", "Nav2 컨테이너"),
    ("pode_fsm", "FSM(pode_fsm)"),
    ("lib/pinky_bringup/bringup", "제조사 bringup"),
    ("battery_publisher", "battery_publisher"),
    ("robot_state_publisher", "robot_state_publisher"),
    ("joint_state_publisher", "joint_state_publisher"),
    ("sllidar_node", "sllidar(라이다)"),
    ("cmd_watchdog", "cmd_watchdog"),
    ("plan_keep", "plan_keep"),
    ("peer_obstacles", "peer_obstacles"),
    ("aisle_first", "aisle_first"),
    ("scan_filter", "scan_filter"),
    ("gst-launch", "카메라 송출(gst-launch)"),
]


def p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(0.95 * (len(v) - 1))))] if v else float("nan")


def labels(path):
    out = {}
    for line in open(path, encoding="utf-8", errors="replace"):
        parts = line.split(None, 2)
        if len(parts) < 3 or not parts[0].isdigit():
            continue
        pid, comm, args = int(parts[0]), parts[1], parts[2].strip()
        m = re.search(r"lib/(nav2_[a-z_]+)/", args)
        node = re.search(r"__node:=([A-Za-z0-9_]+)", args)
        if m:
            out[pid] = f"Nav2 {node.group(1) if node else m.group(1)}"
            continue
        out[pid] = next((name for key, name in RULES if key in args), f"? {comm}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("pids", nargs="+", help="ps -eo pid,comm,args 출력(여럿이면 합침)")
    ap.add_argument("--skip", type=float, default=0.0, help="앞에서 버릴 초")
    a = ap.parse_args()
    name = {}
    for p in a.pids:
        name.update(labels(p))
    board, proc = [], defaultdict(list)
    for r in csv.DictReader(open(a.csv)):
        t = float(r["t_s"])
        if t < a.skip:
            continue
        if r["kind"] == "board":
            board.append(float(r["cpu_pct"]))
        elif r["kind"] == "proc":
            proc[int(r["pid"])].append(float(r["cpu_pct"] or 0))
    rows = sorted(((st.mean(v), p95(v), max(v), len(v), pid) for pid, v in proc.items()), reverse=True)
    total = sum(r[0] for r in rows)
    b = st.mean(board)
    print(f"표본 {len(board)} s | 보드 평균 {b:.1f} % (한 코어 기준 {b * 4:.1f}) p95 {p95(board):.1f} 최대 {max(board):.1f}")
    print("| 프로세스 | pid | 평균 | p95 | 최대 | 표본 |")
    print("|---|---|---|---|---|---|")
    for m, q, x, n, pid in rows:
        print(f"| {name.get(pid, '?')} | {pid} | {m:.1f} | {q:.1f} | {x:.1f} | {n} |")
    print(f"| 기록한 프로세스 합 | | {total:.1f} | | | |")
    print(f"| 기록하지 않은 몫(보드×4 − 합) | | {b * 4 - total:.1f} | | | |")


if __name__ == "__main__":
    main()
