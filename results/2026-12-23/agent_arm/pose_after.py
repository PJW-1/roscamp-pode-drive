#!/usr/bin/env python3
"""비교 판이 끝난 뒤에만 쓰는 재기(판정에는 쓰지 않는다): 고장이 끝난 때 관제가 알던 위치가 참 자리와 얼마나 달랐나.

pose_after.py <판들이 있는 폴더> [판 이름 ...]
고장마다 풀린 때(못 풀면 치운 때)의 위치 · 방향 오차와, 고장 동안 15 cm나 20도를 넘게 틀린 채 있던 시간을 찍는다.
W 도크 앞(DOCK_FRONT)에서 도킹이 바로 실패한 것은 그때의 참 자세를 찍는다.
"""
import csv
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

RUNS = "RA1 RB1 RA2 RB2 RA3 RB3 GA1 GB1 GA2 GB2 GA3 GB3".split()
WRONG_CM, WRONG_DEG, STEP_S = 15.0, 20.0, 0.5


def near(rows, t):
    return rows[min(bisect_left(rows, (t,)), len(rows) - 1)]


def read(folder):
    truth, said = {}, {}
    with open(folder / "truth.csv", encoding="utf-8") as f:
        for d in csv.DictReader(f):
            truth.setdefault(d["robot"], []).append(tuple(float(d[k]) for k in ("t", "x", "y", "yaw")))
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for line in f:
            if '"on_robot_state"' in line:
                d = json.loads(line)
                robot, x, y, yaw = d["args"][:4]
                said.setdefault(robot, []).append((d["t"], x, y, yaw))
    with open(folder / "fleet_events.csv", encoding="utf-8") as f:
        events = [(float(d["t"]), d["source"], d["code"], d["detail"]) for d in csv.DictReader(f)]
    return truth, said, events


def error(truth, said, robot, t):
    q = near(said[robot], t)
    p = near(truth[robot], q[0])
    return math.dist(q[1:3], p[1:3]) * 100.0, math.degrees(abs(math.remainder(q[3] - p[3], math.tau)))


def show(folder):
    truth, said, events = read(folder)
    for f in json.loads((folder / "pick.json").read_text(encoding="utf-8"))["faults"]:
        robot, t0, t1 = f["robot"], f["injected"], f["cleared"]
        end = t0 + f["stuck_after_s"] + f["took_s"] if f["took_s"] else t1
        cm, deg = error(truth, said, robot, end)
        steps = [error(truth, said, robot, t0 + 2.0 + k * STEP_S) for k in range(int((t1 - t0 - 2.0) / STEP_S))]
        wrong = sum(a > WRONG_CM or b > WRONG_DEG for a, b in steps) * STEP_S
        print(f"{folder.name} {f['id']} {robot} {f['outcome']:6} error {cm:5.1f} cm {deg:4.0f} deg, wrong for {wrong:4.1f} s"
              + (f", isolated {f['isolated_after_s']} s later" if "isolated_after_s" in f else ""))
    for t, robot, code, detail in events:
        if code == "DOCK_FRONT" and "W_F" in detail and any(
                r == robot and c == "GOAL_RETRY" and "DOCK_FAILED" in d and t < u < t + 1.0 for u, r, c, d in events):
            _, x, y, yaw = near(truth[robot], t)
            print(f"{folder.name} {robot} dock failed at once at {t:.1f} s: really at ({x:.3f}, {y:.3f}) {math.degrees(yaw):.0f} deg")


if __name__ == "__main__":
    root = Path(sys.argv[1]).expanduser()
    for name in sys.argv[2:] or RUNS:
        show(root / name)
