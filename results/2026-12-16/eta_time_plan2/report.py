"""run_plan2.py 결과를 표와 판정으로. 차이는 같은 seed끼리 짝짓고, 표준오차 2배 안이면 '같음'으로 본다."""
import math
import re
import statistics as st

OFF, ON = "끔", "켬"
LIMIT_S = 900.0


def rate(r):
    return 0.0 if r["orders_end"] is None else r["shipped"] / (r["orders_end"] / 60.0)


def lap(r):
    return LIMIT_S if r["lap_s"] is None else r["lap_s"]


def cover(r):
    m = re.search(r"covered ([\d.]+)", r["lap_note"] or "")
    return float(m[1]) if m else 0.0


WHAT = [("줄 앞에서 선 시간(s)", lambda r: r["line_wait_s"], 1), ("첫 바퀴(s)", lap, 1), ("주문/분", rate, 4),
        ("완전 정지(회)", lambda r: r["stops"], 2), ("운반 구역 앞 기다림(s)", lambda r: r["dock_wait_s"], 1),
        ("덮은 비율", cover, 3), ("첫 바퀴 빈틈(개)", lambda r: r["first_lap"]["CLEAN_GAP"], 1),
        ("빈틈 길이(m)", lambda r: r["gap_m"], 2),
        ("첫 바퀴 줄 미룸(번)", lambda r: r["first_lap"]["CLEAN_LINE_DEFERRED"], 1),
        ("다음 줄 먼저(번)", lambda r: r["first_lap"]["CLEAN_LINE_AHEAD"], 1),
        ("합류 감속(번)", lambda r: r["codes"]["MERGE_SLOWDOWN"], 1)]


def paired(on, off, f):
    d = [f(a) - f(b) for a, b in zip(on, off, strict=True)]
    return st.mean(d), (st.stdev(d) / math.sqrt(len(d)) if len(d) > 1 else math.nan)


def word(mean, se):
    return "같음" if abs(mean) <= 2 * se else ("늘어남" if mean > 0 else "줄어듦")


def report(runs) -> str:
    seeds = sorted({r["seed"] for r in runs})
    cells = list(dict.fromkeys(r["cell"] for r in runs))
    q = {c: [next(r for r in runs if r["cell"] == c and r["seed"] == s) for s in seeds] for c in cells}
    rows = ["| 잰 것(판마다 평균) | " + " | ".join(cells) + " |", "|" + "---|" * (len(cells) + 1)]
    for name, f, n in WHAT:
        rows.append(f"| {name} | " + " | ".join(f"{st.mean(map(f, q[c])):.{n}f}" for c in cells) + " |")
    for name, f in (("위반(모든 판)", lambda r: len(r["violations"])), ("몸 닿기 직전 멈춤(모든 판)", lambda r: r["guard_stops"]),
                    ("주문 못 끝낸 판", lambda r: r["orders_end"] is None or r["shipped"] < 6),
                    ("첫 바퀴 못 끝낸 판", lambda r: r["lap_s"] is None)):
        rows.append(f"| {name} | " + " | ".join(str(sum(map(f, q[c]))) for c in cells) + " |")
    rows.append("| 최소 거리(m) | " + " | ".join(f"{min(r['min_gap'] for r in q[c]):.4f}" for c in cells) + " |")
    rows += ["", "짝지은 차이(칸 − 끔, 평균 ± 표준오차):", "", "| 잰 것 | " + " | ".join(cells[1:]) + " |",
             "|" + "---|" * len(cells)]
    for name, f, n in WHAT:
        out = [paired(q[c], q[OFF], f) for c in cells[1:]]
        rows.append(f"| {name} | " + " | ".join(f"{m:+.{n}f} ± {e:.{n}f} ({word(m, e)})" for m, e in out) + " |")
    on, off = q[ON], q[OFF]
    wait, first, orders = (word(*paired(on, off, f)) for _, f, _ in WHAT[:3])
    checks = [(f"1. 줄 앞에서 선 시간({wait}) 또는 첫 바퀴({first})가 줄어듦", "줄어듦" in (wait, first)),
              (f"2. 주문/분이 끔보다 나쁘지 않음({orders})", orders != "줄어듦"),
              ("3. 접촉 · 위반 0", not any(r["violations"] or r["guard_stops"] for r in on))]
    rows += ["", *(f"- {name}: {'통과' if ok else '미달'}" for name, ok in checks),
             f"- **판정: {'합격' if all(ok for _, ok in checks) else '미달'}**"]
    for c in cells:
        rows += [f"- 위반({c}, seed {r['seed']}): {v}" for r in q[c] for v in r["violations"]]
    return "\n".join(rows)
