#!/usr/bin/env python3
"""headless_v2.py 출력을 묶음(판 · 구성 · 장면)마다 표로 찍는다. python3 table.py <v2_runs.json>"""
import json
import statistics
import sys

rows = json.load(open(sys.argv[1], encoding="utf-8"))
KEYS = ("lap_s", "covered", "left_cells", "skips", "skip_cells", "retry_rounds", "retry_failed",
        "near_defers", "deferred", "skipped", "box_alerts", "false_no_point", "false_far", "stuck")


def cell(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return "-"
    lo, hi, mid = min(vals), max(vals), statistics.median(vals)
    fmt = (lambda v: f"{v:.3f}") if any(isinstance(v, float) and v < 1.5 for v in vals) else (
        lambda v: f"{v:g}")
    return fmt(mid) if lo == hi else f"{fmt(mid)} ({fmt(lo)}~{fmt(hi)})"


groups = {}
for r in rows:
    groups.setdefault((r["h"], r["config"], r["spot"]), []).append(r)
print("| 판 | 구성 | 장면 | 판 수 | 바퀴 끝 | " + " | ".join(KEYS) + " |")
print("|" + "---|" * (5 + len(KEYS)))
for (h, c, s), rs in sorted(groups.items()):
    done = sum(r["lap_s"] is not None for r in rs)
    print(f"| {h} | {c} | {s} | {len(rs)} | {done}/{len(rs)} | "
          + " | ".join(cell([r[k] for r in rs]) for k in KEYS) + " |")
