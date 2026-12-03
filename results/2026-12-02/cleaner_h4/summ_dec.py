"""분해 측정 요약: python3 summ_dec.py  (off_*.json, on_*.json, dec_<변형>_*.json을 읽어 표를 찍는다)"""
import json
import statistics as st
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(path):
    return {(r["condition"], r["seed"]): r for r in json.load(open(path))["runs"]}


def row(runs, cond, base):
    rs = [r for (c, _), r in sorted(runs.items()) if c == cond]
    dl = [r["orders_end"] - runs[(base, r["seed"])]["orders_end"] for r in rs if r["orders_end"] is not None]
    ev = lambda k: sum(r["clean_yield_events"].get(k, 0) for r in rs)  # noqa: E731
    cause = lambda k: sum(r["defer_causes"][k] for r in rs)  # noqa: E731
    return [len(rs), sum(r["stalled_at"] is not None for r in rs), sum(len(r["violations"]) for r in rs),
            ev("CLEAN_STUCK"), sum(r["lap_s"] is not None and not r["skipped"] for r in rs),
            f"{st.mean(r['covered_received'] for r in rs):.3f}", f"{st.median(dl):.1f}", f"{st.mean(dl):.1f}",
            f"{max(dl):.1f}", sum(x > 20 for x in dl), ev("CLEAN_YIELD"), cause("R2"), cause("R4")]


HEAD = ["조건", "판", "막힌 판", "위반", "STUCK", "바퀴 끝낸 판", "덮은 비율", "지연 가운데 s", "지연 평균 s",
        "지연 최대 s", "20 s 넘음", "CLEAN_YIELD", "미룸 R2", "미룸 R4"]
NAMES = (("off", "끔"), ("dec_band", "띠만 실제 경로"), ("dec_base", "base만 실제 경로"),
         ("dec_first1", "둘 다, 첫 구간은 첫 점까지"), ("on", "켬(둘 다, 첫 구간은 조각 끝까지)"))
for lay, cond, base in (("v7", "default", "no_cleaner"), ("d2", "d2_default", "d2_no_cleaner")):
    print(f"\n{lay}\n")
    print("| " + " | ".join(HEAD) + " |")
    print("|" + "---|" * len(HEAD))
    for stem, label in NAMES:
        path = HERE / f"{stem}_{lay}.json"
        if path.exists():
            print("| " + " | ".join(str(v) for v in [label, *row(load(path), cond, base)]) + " |")
