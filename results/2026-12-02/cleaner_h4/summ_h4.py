"""헤드리스 H4 끔 / 켬 요약: python3 summ_h4.py [폴더]  (그 폴더(기본: 이 폴더)의 off_*.json, on_*.json과 앞 브랜치의 after_*.json을 읽는다)"""
import json
import statistics as st
import sys
from pathlib import Path

REF = Path(__file__).resolve().parent.parent / "cleaner_v7_stuck"
HERE = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parent
SAME = ("orders_end", "t_end", "stalled_at", "violations", "clean_yield_events", "lap_s", "lines_done",
        "covered_received", "min_gap", "deferrals", "skipped")


def load(path):
    return {(r["condition"], r["seed"]): r for r in json.load(open(path))["runs"]}


def row(runs, cond, base):
    rs = [r for (c, _), r in sorted(runs.items()) if c == cond]
    out = {"n": len(rs), "stalled": sum(r["stalled_at"] is not None for r in rs),
           "unfinished": sum(r["orders_end"] is None for r in rs),
           "violations": sum(len(r["violations"]) for r in rs),
           "orders_end_mean": round(st.mean(r["orders_end"] for r in rs if r["orders_end"] is not None), 1)}
    if rs[0]["kind"] == "no_cleaner":
        return out
    ev = {}
    for r in rs:
        for k, v in r["clean_yield_events"].items():
            ev[k] = ev.get(k, 0) + v
    dl = [r["orders_end"] - runs[(base, r["seed"])]["orders_end"] for r in rs if r["orders_end"] is not None]
    out.update(stuck=ev["CLEAN_STUCK"], stuck_runs=sum(r["clean_yield_events"]["CLEAN_STUCK"] > 0 for r in rs),
               laps_clean=sum(r["lap_s"] is not None and not r["skipped"] for r in rs),
               lap_unfinished=sum(r["lap_s"] is None for r in rs),
               covered=round(st.mean(r["covered_received"] for r in rs), 3),
               delay_mean=round(st.mean(dl), 1), delay_median=round(st.median(dl), 1),
               delay_max=round(max(dl), 1), delay_gt20=sum(x > 20 for x in dl), events=ev)
    for key in ("clean_home_why", "way_changed"):
        if all(key in r for r in rs):
            out[key] = {k: sum(r[key][k] for r in rs) for k in rs[0][key]}
    plans = [r.get("move_plans") for r in rs if r.get("move_plans")]
    if plans:
        out["move_plans"] = {k: sum(p[k] for p in plans) if k != "points_max" else max(p[k] for p in plans)
                             for k in plans[0]}
    return out


def differing(a, b, cond):
    return sorted(seed for (c, seed), r in a.items()
                  if c == cond and any(r.get(k) != b[(c, seed)].get(k) for k in SAME))


for lay, cond, base, ref in (("v7", "default", "no_cleaner", "after_v7.json"),
                             ("d2", "d2_default", "d2_no_cleaner", "after_d2.json")):
    ref_runs = load(REF / ref)
    off, on = load(HERE / f"off_{lay}.json"), load(HERE / f"on_{lay}.json")
    print(f"== {lay}")
    print("ref(v7-stuck)", row(ref_runs, cond, base))
    for lab, runs in (("off", off), ("on", on)):
        print(lab, "no_cleaner", row(runs, base, base))
        print(lab, cond, row(runs, cond, base))
    for c in (base, cond):
        print(f"seeds differing off vs ref [{c}]:", differing(off, ref_runs, c))
        d = differing(on, off, c)
        print(f"seeds differing on vs off [{c}]: {len(d)}", d)
