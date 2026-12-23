#!/usr/bin/env python3
"""판 기록(OUT/legs/*.json)을 장면 · 방식마다 센다. python3 tools/person_pilot/score.py OUT/legs"""
from __future__ import annotations

import json
import math
import statistics
import sys
from bisect import bisect_right
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent)]
import scene as sc  # noqa: E402


def leg(rec):
    """한 판: 결과, 걸린 시간, 반응 시간, 사람과 가장 가까웠던 거리, 서 있던 시간, 넘김."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = rec["truth"]
    times = [r[0] for r in truth]
    log = [r for r in rec["log"] if t0 <= r["t"] <= t1]
    rows = []
    ltimes = [r["t"] for r in log]
    for t, x, y, vx, vy in rec["person"]:
        if not (truth and log):
            break
        k, j = max(bisect_right(times, t) - 1, 0), max(bisect_right(ltimes, t) - 1, 0)  # 그 시각까지 온 마지막 값
        rows.append((t, truth[k][1:3], (x, y, vx, vy), log[j]["sent"][0]))
    lasts = [b - a for a, b in zip(ltimes, [*ltimes[1:], t1], strict=True)]  # 기록마다 이어진 시간
    return {"scene": rec["scenario"], "arm": rec["controller"], "repeat": rec["repeat"], "status": rec["status"], "time_s": t1 - t0,
            "react_s": sc.reaction(rows), "near_m": min((g[1] for g in rec["gap"]), default=math.inf),
            "stood_s": sum(d for d, r in zip(lasts, log, strict=True) if abs(r["sent"][0]) < 0.005 and abs(r["sent"][1]) < 0.05),
            "help": any(r["help"] for r in log), "tracked": sum(r["person"] is not None for r in log) / max(len(log), 1)}


def rate(k, n):
    p = k / n
    return f"{100 * p:.0f} ± {100 * math.sqrt(p * (1 - p) / n):.0f}"


def table(legs):
    out = ["| 장면 | 방식 | 판 | 도착 % | 사람 충돌 % | 벽 % | 시간 초과 % | 지나가는 시간 s | 반응 s | 가장 가까움 cm | 넘김 |", "|---|---|---|---|---|---|---|---|---|---|---|"]
    for key in dict.fromkeys((r["scene"], r["arm"]) for r in legs):
        g = [r for r in legs if (r["scene"], r["arm"]) == key]
        n = len(g)
        done = [r["time_s"] for r in g if r["status"] == "ok"]
        react = [r["react_s"] for r in g if r["react_s"] is not None and math.isfinite(r["react_s"])]
        never = sum(r["react_s"] == math.inf for r in g)
        cells = [rate(sum(r["status"] == s for r in g), n) for s in ("ok", "person", "wall", "timeout")]
        med = f"{statistics.median(done):.1f}" if done else "-"
        rtxt = (f"{statistics.median(react):.2f}" if react else "-") + (f" (안 함 {never})" if never else "")
        out.append(f"| {key[0]} | {key[1]} | {n} | " + " | ".join(cells) + f" | {med} | {rtxt} | "
                   f"{100 * statistics.median(r['near_m'] for r in g):.1f} | {sum(r['help'] for r in g)} |")
    return out


if __name__ == "__main__":
    rows = [leg(json.loads(p.read_text(encoding="utf-8"))) for p in sorted(Path(sys.argv[1]).glob("*.json"))]
    print("\n".join(table(sorted(rows, key=lambda r: (r["scene"], r["arm"], r["repeat"])))))
