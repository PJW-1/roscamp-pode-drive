"""후진 금지 칸의 후진 비율(docs/mppi_fwd_criteria_2026-12-04.md 3절). ROS 없이 구간 기록(legs/*.json)만 읽는다.
정의는 noshim 칸 `scripts/reverse_time_weighted.py`(origin/exp/mppi-noshim-2026-12-03)의 "시간 가중(기준 멈춤 뺌)"과 같다.
- 후진 명령: /pode1/cmd_vel linear.x < -0.005.
- 무게: 명령이 다음 명령까지 유지된 시간(0.2 s 상한, 구간 끝에서 자름).
- 멈춤 뺌: 참값 위치가 한 점에서 0.05 m 안에 10 s 이상 머문 구간(겹치면 이음)과 겹친 몫을 뺀다.
다른 점: 명령을 칸 bag 대신 구간 기록의 cmd(bench_node가 같은 토픽을 받은 것)에서 읽는다.
"""
from __future__ import annotations

REV_V = -0.005
HOLD_CAP = 0.2
STILL_S = 10.0
MOVE_M = 0.05


def truth_stop_spans(truth):
    """참값 [[t, x, y, yaw], ...]에서 어느 점에서든 MOVE_M 안에 STILL_S 이상 머문 구간을 이어 낸다."""
    raw, n = [], len(truth)
    for i in range(n):
        k = i
        while k + 1 < n and ((truth[k + 1][1] - truth[i][1]) ** 2 + (truth[k + 1][2] - truth[i][2]) ** 2) ** 0.5 < MOVE_M:
            k += 1
        if truth[k][0] - truth[i][0] >= STILL_S:
            raw.append((truth[i][0], truth[k][0]))
    spans = []
    for s, e in raw:
        if spans and s <= spans[-1][1]:
            spans[-1] = (spans[-1][0], max(spans[-1][1], e))
        else:
            spans.append((s, e))
    return spans


def overlap(a, b, spans):
    return sum(max(0.0, min(b, e) - max(a, s)) for s, e in spans)


def leg_reverse(rec) -> dict:
    """구간 하나의 후진 무게. 명령 기록이 없으면 모두 None(0이 아니라 모름)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    cmd = sorted((c for c in rec.get("cmd", []) if t0 <= c[0] <= t1), key=lambda c: c[0])
    if not cmd:
        return {"rev_n": None, "cmd_n": None, "w": None, "w_rev": None, "w_move": None, "w_rev_move": None,
                "stop_s": None}
    spans = truth_stop_spans(sorted((p for p in rec.get("truth", []) if t0 <= p[0] <= t1), key=lambda p: p[0]))
    out = {"rev_n": 0, "cmd_n": len(cmd), "w": 0.0, "w_rev": 0.0, "w_move": 0.0, "w_rev_move": 0.0,
           "stop_s": sum(e - s for s, e in spans)}
    for i, c in enumerate(cmd):
        t = c[0]
        end = min(t + HOLD_CAP, cmd[i + 1][0] if i + 1 < len(cmd) else t1, t1)
        hold = max(0.0, end - t)
        move = hold - overlap(t, end, spans)
        rev = c[1] < REV_V
        out["rev_n"] += rev
        out["w"] += hold
        out["w_rev"] += hold * rev
        out["w_move"] += move
        out["w_rev_move"] += move * rev
    return out


def pooled(rows) -> dict:
    """controller 하나의 구간들을 더한 비율(noshim 표와 같이 구간을 합친 뒤 나눈다). 모르는 구간이 있으면 None."""
    if not rows or any(r["w"] is None for r in rows):
        return {"move_frac": None, "time_frac": None, "rev_n": None, "cmd_n": None}
    w, wr = sum(r["w"] for r in rows), sum(r["w_rev"] for r in rows)
    wm, wrm = sum(r["w_move"] for r in rows), sum(r["w_rev_move"] for r in rows)
    return {"move_frac": wrm / wm if wm else None, "time_frac": wr / w if w else None,
            "rev_n": sum(r["rev_n"] for r in rows), "cmd_n": sum(r["cmd_n"] for r in rows)}
