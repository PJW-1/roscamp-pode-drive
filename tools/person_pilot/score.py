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

JUDGED = {"carry_cross": 20, "clean_cross": 20}  # 판정하는 장면과 그 판 수. 나머지는 기록만 (docs/rl_person_fusion_2026-12-23.md 4절)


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
        k, j = bisect_right(times, t) - 1, bisect_right(ltimes, t) - 1  # 그 시각까지 온 마지막 값
        if min(k, j) < 0:
            continue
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


def sign_p(better, worse):
    """부호 검정(한쪽): 차이가 없다면 better가 이만큼 이상 나올 확률."""
    n = better + worse
    return sum(math.comb(n, k) for k in range(better, n + 1)) / 2**n


def verdicts(legs, base="stop3"):
    """장면 · 방식마다 같은 번호의 stop3와 짝지어 사람 충돌을 견준다."""
    hit = {(r["scene"], r["arm"], r["repeat"]): r["status"] == "person" for r in legs}
    out = ["| 장면 | 방식 | 짝 | stop3만 닿음 | 이 방식만 닿음 | 판정 |", "|---|---|---|---|---|---|"]
    for scene, arm in dict.fromkeys((r["scene"], r["arm"]) for r in legs if r["arm"] != base):
        pairs = [(hit[scene, base, k], v) for (s, a, k), v in hit.items() if (s, a) == (scene, arm) and (scene, base, k) in hit]
        less, more = sum(b and not v for b, v in pairs), sum(v and not b for b, v in pairs)
        word = "낫다" if sign_p(less, more) < 0.05 else "나쁘다" if sign_p(more, less) < 0.05 else "차이를 가려내지 못함"
        word = f"{word} (p {min(sign_p(less, more), sign_p(more, less)):.3f})"
        if len(pairs) != JUDGED.get(scene):
            word = f"판정 못 함 ({JUDGED[scene]}판 가운데 {len(pairs)}판)" if scene in JUDGED else "기록만"
        out.append(f"| {scene} | {arm} | {len(pairs)} | {less} | {more} | {word} |")
    return out


if __name__ == "__main__":
    rows = [leg(json.loads(p.read_text(encoding="utf-8"))) for p in sorted(Path(sys.argv[1]).glob("*.json"))]
    rows.sort(key=lambda r: (r["scene"], r["arm"], r["repeat"]))
    print("\n".join([*table(rows), "", *verdicts(rows)]))
