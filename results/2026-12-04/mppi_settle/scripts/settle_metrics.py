"""넘김 정착 칸의 구간 지표(docs/mppi_settle_criteria_2026-12-04.md 3절). ROS 없이 구간 기록(legs/*.json)만 읽는다.
- 명령 가르기: tools/nav_bench/shim_metrics.label_cmds 그대로(mppi / rot / zero / other).
- 정착 명령: mppi로 갈린 명령 가운데 선속도가 정확히 0인 것이, rot 명령이나 다른 정착 명령 바로 뒤(GAP_S 안)에
  이어질 때. 재개입을 셀 때는 rot으로 바꿔 센다(정착을 기다린 시간이 재개입 시간에 들어간다).
- 재개입: shim_metrics.leg_shim의 mid_reint_cmd_s와 같은 정의(rot 조각, goal XY_TOL 안이면 goal, 시작 전 0.3 s 안에
  경로 도착이 있으면 first(구간 첫 경로) / mid, 나머지 other. 길이 = 마지막 − 첫 + 0.05 s)를 바꾼 명령열에 적용한다.
- 기다린 시간: 정착 명령이 이어진 토막마다 (토막 다음 첫 명령 시각 − 토막 첫 명령 시각). 다음 명령이 구간 안에
  없으면 (마지막 − 첫 + 0.05 s).
"""
from __future__ import annotations

import bisect
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "tools" / "nav_bench"))
import shim_metrics as sm  # noqa: E402

GAP_S = sm.GAP_S
CMD_PERIOD_S = 0.05


def settle_labels(cmd, compute_t):
    """label_cmds에 정착 명령("settle")을 더한 목록."""
    labels = sm.label_cmds(cmd, compute_t)
    for i in range(1, len(cmd)):
        if (labels[i] == "mppi" and cmd[i][1] == 0.0 and labels[i - 1] in ("rot", "settle")
                and cmd[i][0] - cmd[i - 1][0] < GAP_S):
            labels[i] = "settle"
    return labels


def settle_runs(cmd, labels):
    """정착 토막 [(첫, 끝)] 인덱스."""
    runs, i = [], 0
    while i < len(cmd):
        if labels[i] != "settle":
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and labels[j + 1] == "settle":
            j += 1
        runs.append((i, j))
        i = j + 1
    return runs


def leg_settle(rec) -> dict:
    """구간 하나의 정착 · 재개입 지표. TimingShim이 compute_ms를 낸 controller만 값을 내고, 아니면 모두 None."""
    t0, t1 = rec["t_start"], rec["t_end"]
    g = rec["goal"]
    goal_xy = (g["x"], g["y"])
    empty = {"reint_s": None, "reint_n": None, "settle_s": None, "settle_n": None, "settle_waits": None,
             "settle_cmd_n": None}
    compute_t = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    truth = sorted((p for p in rec["truth"] if t0 <= p[0] <= t1), key=lambda p: p[0])
    if not compute_t or not truth:
        return empty
    cmd = [c for c in rec.get("cmd", []) if t0 <= c[0] <= t1]
    if not cmd:
        return empty  # 명령 기록이 없으면 0이 아니라 모름
    kept = [k for k in rec.get("kept", []) if t0 <= k[0] <= t1]
    arr_t = [k[0] for k in kept]
    labels = settle_labels(cmd, compute_t)
    rot_labels = ["rot" if x in ("rot", "settle") else x for x in labels]
    # 경로 기록이 없으면 재개입(중간 경로 뒤 회전)을 가를 수 없다: 모름
    reint_s, reint_n = (0.0, 0) if kept else (None, None)
    for i, j in (sm.episodes(cmd, rot_labels) if kept else []):
        ts, te = cmd[i][0], cmd[j][0]
        pose = sm.pose_at(truth, ts)
        if math.hypot(goal_xy[0] - pose[0], goal_xy[1] - pose[1]) <= sm.XY_TOL:
            continue
        a = bisect.bisect_right(arr_t, ts) - 1
        if a >= 1 and ts - arr_t[a] <= 0.3:
            reint_s += te - ts + CMD_PERIOD_S
            reint_n += 1
    waits = []
    for i, j in settle_runs(cmd, labels):
        end = cmd[j + 1][0] if j + 1 < len(cmd) else cmd[j][0] + CMD_PERIOD_S
        waits.append(end - cmd[i][0])
    return {"reint_s": reint_s, "reint_n": reint_n, "settle_s": sum(waits), "settle_n": len(waits),
            "settle_waits": waits, "settle_cmd_n": sum(x == "settle" for x in labels)}
