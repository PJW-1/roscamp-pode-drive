#!/usr/bin/env python3
"""2차 후보 고르기(판 전 기준 criteria_v3.md): python3 pick_candidate.py <원자료 폴더> [갈래 ...]

0. 기준 NavFn이 끝까지 돌지 못했거나 실패 다리가 있거나 길이 합이 없으면 고르지 않는다.
1. 자격: 끝까지 돈 갈래(끝 코드 0), 실패 다리 0, 길이 합 있음, PC 전체 p95 <= 250 ms.
2. 자격 있는 갈래 중 길이 합이 NavFn 길이 합에 가장 가까운 것. 가장 가까운 것과 차이가 TIE_M 안이면 같은 것으로 본다.
3. 같은 것끼리는 p95가 낮은 것. p95도 같으면 VARIANTS 순서(지금 설정이 앞).
"""
import math
import sys
from pathlib import Path

import summarize as sm

P95_MAX_MS = 250.0
TIE_M = 0.1


def pick(totals: dict):
    """(고른 갈래 또는 None, 갈래마다 자격 이유) 를 낸다."""
    nav = totals.get("navfn")
    if nav is None or math.isnan(nav["length"]) or not nav["complete"] or nav["failed_legs"]:
        return None, {"navfn": "기준 NavFn이 없거나 불완전하거나 실패 다리가 있어 고르지 않음"}
    why, ok = {}, []
    for v, t in totals.items():
        if v == "navfn":
            continue
        if not t["complete"]:
            why[v] = "끝까지 못 돎"
        elif t["failed_legs"]:
            why[v] = f"실패 다리 {t['failed_legs']}"
        elif math.isnan(t["length"]):
            why[v] = "길이 합 없음"
        elif t["p95"] is None or t["p95"] > P95_MAX_MS:
            why[v] = f"p95 {t['p95']} > {P95_MAX_MS}"
        else:
            why[v] = "자격"
            ok.append(v)
    if not ok:
        return None, why
    gap = {v: abs(totals[v]["length"] - nav["length"]) for v in ok}
    best = min(gap.values())
    tied = [v for v in ok if round(gap[v] - best, 6) <= TIE_M]
    order = {v: i for i, v in enumerate(sm.VARIANTS)}
    chosen = min(tied, key=lambda v: (totals[v]["p95"], order[v]))
    for v in ok:
        why[v] = f"자격, NavFn과 길이 합 차이 {gap[v]:.3f} m" + (" (같은 묶음)" if v in tied else "")
    return chosen, why


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("usage: pick_candidate.py FOLDER [variant ...]")
    picked = sys.argv[2:] or sm.variants_in(Path(sys.argv[1]))
    data = sm.load(Path(sys.argv[1]), picked)
    chosen, why = pick(sm.totals(data))
    print("## 고르기 (criteria_v3.md)\n")
    for v, w in why.items():
        print(f"- {sm.SHORT.get(v, v)} (`{v}`): {w}")
    for v, rc in sm.MISSING.items():
        print(f"- {sm.SHORT.get(v, v)} (`{v}`): 결과 없음, rc={rc}")
    print(f"\n고른 갈래: {sm.SHORT[chosen] + ' (`' + chosen + '`)' if chosen else '없음'}")
