"""Gazebo 판에서 청소 로봇이 운반 로봇 때문에 선 시간과, 운반 로봇이 청소 로봇 옆을 지난 횟수를 센다.

관제 안을 엿볼 수 없으므로(헤드리스의 run_wait.Standing) 관제 사건과 참 자세만 쓴다. 헤드리스 판에서 둘이 얼마나 같은지는
check_stand.py가 견준다.
"""
from __future__ import annotations

import math
import re

CLEANER, STILL_MPS, STILL_RPS, NEAR_M = "pode3", 0.01, 0.05, 0.30
WAITS = ("CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED")


def reasons(events) -> list:
    """[(때, 운반 로봇 때문에 설 차례인가)]. events: (때, 로봇, 코드, 글), 시간 순서.
    비키기(CLEAN_YIELD) 뒤 새 줄을 보낼 때까지, 운반 로봇 이름이 든 줄 앞 기다림, 집으로 피한 뒤 다시 나갈 때까지."""
    out, home = [(-math.inf, False)], False
    for t, robot, code, text in events:
        if robot != CLEANER:
            continue
        if code == "CLEAN_HOME":
            home = bool(re.search(r"pode[12]", text))
            out.append((t, home))
        elif code == "CLEAN_YIELD":
            out.append((t, True))
        elif code in WAITS and not home:
            out.append((t, bool(re.search(r"pode[12]", text))))
        elif code == "CLEAN_SENT" and not text.startswith(("yield", "bay_in", "back")):
            home = False
            out.append((t, False))
        elif code == "CLEAN_LAP_DONE":
            out.append((t, False))
            break
    return out


def stand_s(track, events, others=()) -> tuple:
    """(운반 로봇 때문에 선 시간, 그중 어느 운반 로봇도 0.30 m 안에 없던 시간). track: (때, x, y, yaw), 나간 뒤부터 첫 바퀴가 끝날 때까지.
    others: 운반 로봇들의 track(같은 때에 맞춘 것). 0.2 s 동안의 움직임으로 섰는지 본다."""
    why, k, total, idle, left = reasons(events), 0, 0.0, 0.0, False
    start = track[0]
    for i in range(1, len(track)):
        t, x, y, yaw = track[i]
        dt = t - track[i - 1][0]
        left = left or math.dist((x, y), start[1:3]) > 0.02
        while k + 1 < len(why) and why[k + 1][0] <= t:
            k += 1
        j = i
        while j > 0 and t - track[j][0] < 0.2 - 1e-9:
            j -= 1
        span = t - track[j][0]
        still = (math.dist((x, y), track[j][1:3]) < STILL_MPS * span
                 and abs(math.remainder(yaw - track[j][3], math.tau)) < STILL_RPS * span)
        if left and why[k][1] and still:
            total += dt
            if others and min(math.dist((x, y), o[i][1:3]) for o in others) > NEAR_M:
                idle += dt
    return round(total, 1), round(idle, 1)


def passes(times, gaps, speeds, near=0.10) -> list:
    """운반 로봇 한 대가 청소 로봇 옆을 지난 때들. 몸 틈이 near 안인 동안을 한 번으로 본다(1 s 안에 다시 들면 같은 번).
    [{t, s, min_gap, stood_s, moved}]: 시작, 길이, 최소 몸 틈, 그동안 운반 로봇이 선 시간, 운반 로봇이 0.2 s 넘게 움직였는가."""
    out = []
    for i, (t, gap) in enumerate(zip(times, gaps, strict=True)):
        if gap > near:
            continue
        if not out or t - out[-1]["end"] > 1.0:
            out.append({"t": t, "end": t, "min_gap": gap, "stood_s": 0.0})
        hit = out[-1]
        if i and hit["end"] < t:
            hit["stood_s"] += (t - times[i - 1]) * (speeds[i] < STILL_MPS)
        hit["end"], hit["min_gap"] = t, min(hit["min_gap"], gap)
    return [{"t": round(p["t"], 1), "s": round(p["end"] - p["t"], 1), "min_gap": round(p["min_gap"], 4),
             "stood_s": round(p["stood_s"], 1), "moved": p["end"] - p["t"] - p["stood_s"] > 0.2 + 1e-6} for p in out]
