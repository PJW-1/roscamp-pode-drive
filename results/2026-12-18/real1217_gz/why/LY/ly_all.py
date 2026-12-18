#!/usr/bin/env python3
"""판마다 LOCAL_YIELD(wait)와 청소 로봇 closes in 멈춤이 날 때, 가장 가까운 로봇과의 중심 거리(관제가 받은 자세)와
그 앞 3 s 동안 가장 가까웠던 거리, 그때 청소 로봇이 집으로 가는 중이었는지를 적는다.
ly_all.py <out 폴더> (out/<판>/fleet_record.jsonl.gz)"""
import gzip
import json
import math
import sys
from pathlib import Path

out = Path(sys.argv[1])
for run in ("run1", "box3_1", "box3_2", "box3_3"):
    rows = [json.loads(x) for x in gzip.open(out / run / "fleet_record.jsonl.gz", "rt") if x.strip()]
    track = {}
    homing = []  # (시작, 끝) 청소 로봇이 CLEAN_HOME을 낸 뒤 CLEAN_AT_HOME까지
    start = None
    events = []
    for r in rows:
        t = r.get("t")
        if r.get("in") == "on_robot_state":
            a = r["args"]
            track.setdefault(a[0], []).append((t, a[1], a[2]))
        if r.get("out") == "EventOut":
            code = r["code"]
            if code == "CLEAN_HOME":
                start = t
            if code == "CLEAN_AT_HOME" and start is not None:
                homing.append((start, t))
                start = None
            if (code == "LOCAL_YIELD" and r["detail"] == "wait") or (
                    code == "CLEAN_YIELD" and "closes in" in r["detail"]):
                events.append((t, r["robot"], code, r["detail"]))
    if start is not None:
        homing.append((start, math.inf))

    def at(name, t):
        tr = [p for p in track.get(name, []) if p[0] <= t]
        return tr[-1][1:] if tr else None

    print(f"== {run}: 청소 로봇 집으로 가는 동안 {[(round(a, 1), round(b, 1)) for a, b in homing]}")
    last = {}
    for t, robot, code, detail in events:
        if code == "CLEAN_YIELD" and last.get(robot, -9) > t - 1.0:
            last[robot] = t
            continue  # 같은 멈춤이 0.2 s마다 되풀이되는 것은 첫 줄만
        last[robot] = t
        here = at(robot, t)
        best = None
        for other in track:
            if other == robot:
                continue
            o = at(other, t)
            if o is None or here is None:
                continue
            d = math.dist(here, o)
            lo = min((math.dist(at(robot, s) or here, at(other, s) or o) for s in
                      [t - 3 + k * 0.1 for k in range(31)]), default=d)
            if best is None or d < best[1]:
                best = (other, d, lo)
        home = any(a <= t <= b for a, b in homing)
        print(f"{t:7.1f} {robot} {code:11s} {detail[:40]:40s} 가장 가까운 {best[0]} 중심 {best[1]:.3f} m"
              f" (앞 3 s 최소 {best[2]:.3f}), 청소 로봇 집행 {'예' if home else '아니오'}")
