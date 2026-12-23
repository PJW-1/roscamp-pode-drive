#!/usr/bin/env python3
"""위치를 잘못 안 채 달린 횟수(README.md 2절). lost_drive.py <판 폴더> [...]
관제가 아는 자세(fleet_record.jsonl의 상태 보고)와 참 자세(truth.csv)를 같은 시각끼리 견준다. 운반 로봇만 본다.
한 번: 오차가 WRONG_CM이나 WRONG_DEG를 넘은 동안 참 자리로 TRAVEL_M 넘게 움직임. JOIN_S보다 짧게 맞았다가 다시 틀린 것은 한 번으로 잇되, 맞은 사이에 움직인 거리는 넣지 않는다.
로봇을 손으로 옮긴 때(고장 넣기 · 사람 역할)부터 GRACE_S 동안은 새 자리를 알리는 중이라 보지 않는다. 옮긴 거리도 움직인 거리에 넣지 않는다."""
import csv
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

WRONG_CM, WRONG_DEG = 15.0, 20.0  # agent_arm/pose_after.py와 같다
TRAVEL_M = 0.20  # 후진 하나(가장 길어도 15 cm)만으로는 넘지 않는 거리
JOIN_S = 1.0
GRACE_S = 2.0
TOP_MPS = 0.30  # 자리 기록 사이가 이보다 빠르면 손으로 옮긴 것이다(fault_judge._dense와 같다)
CARRIERS = ("pode1", "pode2")


def read(folder):
    truth, said = {}, {}
    with open(folder / "truth.csv", encoding="utf-8") as f:
        for d in csv.DictReader(f):
            truth.setdefault(d["robot"], []).append(tuple(float(d[k]) for k in ("t", "x", "y", "yaw")))
    with open(folder / "fleet_record.jsonl", encoding="utf-8") as f:
        for r in map(json.loads, (line for line in f if '"on_robot_state"' in line)):
            robot, x, y, yaw = r["args"][:4]
            said.setdefault(robot, []).append((r["t"], x, y, yaw))
    faults = [json.loads(line) for line in (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()]
    return truth, said, faults


def episodes(truth, said, moved_at=()):
    """한 로봇의 틀린 채 달린 구간들 [(시작, 끝, 움직인 m, 가장 큰 오차 cm, 도)]."""
    times, gone = [p[0] for p in truth], [0.0]
    jumps = list(moved_at)
    for a, b in zip(truth, truth[1:], strict=False):
        d = math.dist(a[1:3], b[1:3])
        jump = d > 0.01 + TOP_MPS * (b[0] - a[0])
        if jump:
            jumps.append(b[0])
        gone.append(gone[-1] + (0.0 if jump else d))
    out, cur, was = [], None, None  # was: 바로 앞 보고도 틀렸으면 그때의 참 자리 번호
    for t, x, y, yaw in said:
        k = min(bisect_left(times, t), len(truth) - 1)
        p = truth[k]
        cm, deg = math.dist((x, y), p[1:3]) * 100.0, math.degrees(abs(math.remainder(yaw - p[3], math.tau)))
        if any(0.0 <= t - j < GRACE_S for j in jumps):
            if cur:
                out.append(cur)
            cur = was = None
            continue
        if cm > WRONG_CM or deg > WRONG_DEG:
            if cur is None:
                cur = [t, t, 0.0, 0.0, 0.0]
            cur[1], cur[2], cur[3], cur[4] = t, cur[2] + (gone[k] - gone[was] if was is not None else 0.0), max(cur[3], cm), max(cur[4], deg)
            was = k
            continue
        was = None  # 맞은 동안의 거리는 넣지 않는다
        if cur and t - cur[1] >= JOIN_S:
            out.append(cur)
            cur = None
    if cur:
        out.append(cur)
    return [(round(a, 1), round(b, 1), round(m, 2), round(cm), round(deg)) for a, b, m, cm, deg in out if m > TRAVEL_M]


def lost(folder):
    """[(로봇, 고장, 시작, 끝, m, cm, 도)]. 고장은 그 로봇에 마지막으로 넣은 것."""
    truth, said, faults = read(Path(folder))
    put = [(f["t"], f["target"], f["fault"]) for f in faults if f["what"] == "injected"]
    hand = [(f["t"], f.get("target") or f.get("robot")) for f in faults if f["what"] in ("injected", "put_aside")]
    out = []
    for robot in CARRIERS:
        for ep in episodes(truth[robot], said[robot], [t for t, r in hand if r == robot]):
            last = [fid for t, r, fid in put if r == robot and t <= ep[1]]
            out.append((robot, last[-1] if last else "-", *ep))
    return out


if __name__ == "__main__":
    total = 0
    for name in sys.argv[1:]:
        got = lost(name)
        total += len(got)
        print(f"{Path(name).name} {len(got)}")
        for robot, fid, a, b, m, cm, deg in got:
            print(f"   {robot} after {fid}: {a:.1f} ~ {b:.1f} s, drove {m:.2f} m, off by up to {cm} cm {deg} deg")
    print("total", total)
