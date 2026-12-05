"""runs/runs_locks.json · runs/runs_nolocks.json을 조건별 표로. 정의는 CRITERIA.md.

    python analyze.py runs > tables.md
"""
from __future__ import annotations

import json
import math
import sys
from collections import Counter
from pathlib import Path

ARMS = ("locks", "nolocks")
CONDS = ("default", "no_cleaner", "d2_default", "d2_no_cleaner", "t3", "d2_t3")


def ms(xs):
    """평균, 2 SE. 표본이 둘 미만이면 SE는 nan."""
    xs = [x for x in xs if x is not None]
    if not xs:
        return math.nan, math.nan, 0
    m = sum(xs) / len(xs)
    if len(xs) < 2:
        return m, math.nan, len(xs)
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))
    return m, 2 * sd / math.sqrt(len(xs)), len(xs)


def f(m, se, digits=1):
    return f"{m:.{digits}f} ± {se:.{digits}f}"


def main():
    root = Path(sys.argv[1] if len(sys.argv) > 1 else "runs")
    data = {a: json.loads((root / f"runs_{a}.json").read_text(encoding="utf-8"))["runs"]
            for a in ARMS}
    by = {a: {(r["condition"], r["seed"]): r for r in data[a]} for a in ARMS}
    print("# 잠금 켬(locks) · 끔(nolocks) 헤드리스 표\n")
    print("평균 ± 2 SE(seed 판마다 한 값). 주문 완료는 끝낸 판만.\n")
    print("| 조건 | 갈래 | 판 | 끝냄 | 멈춤 | 900 s | 주문 완료 s | 기다림 s(운반 합) | 이동 s | "
          "마주침 운반-운반 | 운반-청소 | 최소 운반 거리 m | 교착 짝(판/회) | 전체 멈춤(판/회) | "
          "실패 사건 | SHIPPED 아님 | guard_stops | ZONE_WAIT | BLOCKED | 불변식 위반 |")
    print("|" + "---|" * 20)
    for c in CONDS:
        for a in ARMS:
            rs = [r for (cc, _), r in sorted(by[a].items()) if cc == c]
            if not rs:
                continue
            done = [r for r in rs if r["orders_end"] is not None]
            stalled = sum(1 for r in rs if r["orders_end"] is None and r["stalled_at"] is not None)
            limit = len(rs) - len(done) - stalled
            fails = sum(sum(r["fails"].values()) for r in rs)
            cells = [c, a, len(rs), len(done), stalled, limit,
                     f(*ms([r["orders_end"] for r in done])[:2]),
                     f(*ms([r["wait_s"] for r in rs])[:2]),
                     f(*ms([r["travel_s"] for r in rs])[:2]),
                     f(*ms([r["enc_tt"] for r in rs])[:2], 2),
                     f(*ms([r["enc_tc"] for r in rs])[:2], 2),
                     f"{min(r['min_tt_m'] for r in rs):.3f}",
                     f"{sum(1 for r in rs if r['dl_pair'])}/{sum(r['dl_pair'] for r in rs)}",
                     f"{sum(1 for r in rs if r['dl_all'])}/{sum(r['dl_all'] for r in rs)}",
                     fails, sum(r["not_shipped"] for r in rs), sum(r["guard_stops"] for r in rs),
                     sum(r["zone_waits"] for r in rs), sum(r["blocked_events"] for r in rs),
                     sum(r["violations"] for r in rs)]
            print("| " + " | ".join(str(x) for x in cells) + " |")
    print("\n## 짝 차이 B − A (같은 조건 · seed)\n")
    print("| 조건 | 주문 완료 s(둘 다 끝낸 판) | n | 기다림 s | 마주침 운반-운반 | "
          "완료 · 기다림 값이 다른 판 수 |")
    print("|---|---|---|---|---|---|")
    for c in CONDS:
        keys = sorted(k for k in by["locks"] if k[0] == c and k in by["nolocks"])
        if not keys:
            continue
        pa = [(by["locks"][k], by["nolocks"][k]) for k in keys]
        both = [(x, y) for x, y in pa if x["orders_end"] is not None and y["orders_end"] is not None]
        m, se, n = ms([y["orders_end"] - x["orders_end"] for x, y in both])
        w = ms([y["wait_s"] - x["wait_s"] for x, y in pa])
        e = ms([y["enc_tt"] - x["enc_tt"] for x, y in pa], )
        diff = sum(1 for x, y in pa if x["orders_end"] != y["orders_end"]
                   or x["wait_s"] != y["wait_s"])
        print(f"| {c} | {f(m, se)} | {n} | {f(*w[:2])} | {f(*e[:2], 2)} | {diff} |")
    print("\n## 실패 사건 코드\n")
    for a in ARMS:
        total = Counter()
        for r in data[a]:
            total.update(r["fails"])
        print(f"- {a}: {dict(total) or '없음'}")
    print("\n## 교착 일화 목록 (조건, seed, 짝, 시작, 끝)\n")
    for a in ARMS:
        rows = [(r["condition"], r["seed"], *d) for r in data[a] for d in r["dl_list"]]
        print(f"- {a}: {len(rows)}회")
        for row in rows[:30]:
            print(f"  - {row}")


if __name__ == "__main__":
    main()
