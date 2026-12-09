"""판 전 기준(../criteria.md) 5절의 칸 합격과 7절의 적기만 하는 셈을 analysis_<칸>.jsonl에서 낸다.

python3 cell_summary.py ~/gz_runs/rs1210/analysis_*.jsonl [--stops ~/gz_runs/rs1210] > cells.md

칸 합격: 유효 판(verdict가 invalid가 아님)이 모두 pass. lap_new는 덧붙여 참 덮음 평균이 lap_off · lap_main
평균 − 0.005 이상(각 칸에 덮음이 있는 유효 판이 2개 미만이면 그 비교는 판정 못 함, lap_new도 합격 아님).
STOP_<칸> 표지(같은 항목 두 판 깨짐)가 있으면 그 칸은 불합격이다(그 판들이 이미 fail).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

COVER_TOL = 0.005
MIN_VALID = 3  # 판정하는 칸(new)에 필요한 유효 판 수(criteria.md 5절)
ITEMS = ("R1_contact_0", "R2_blocked_at_cart", "R3_false_blocked_0", "R4_done", "R5_stuck_0")
SWITCH_KEYS = ("uncleaned", "box_backup", "line_nav", "retry_later", "retry", "give_up", "nav_quit")


def load(paths):
    rows = []
    for p in paths:
        for line in Path(p).read_text(encoding="utf-8").splitlines():
            if line.strip():
                rows.append(json.loads(line))
    return rows


def key_of(r):
    f = r["facts"]
    return f"{f['scene']}_{f['cell']}"


def mean(xs):
    return None if not xs else sum(xs) / len(xs)


def cell_stats(rows):
    out = {}
    for r in rows:
        k = key_of(r)
        s = out.setdefault(k, {"runs": [], "valid": 0, "pass": 0, "fail": 0, "undetermined": 0, "invalid": 0,
                               "item_fail": {}, "covers": [], "min_gap_mm": None, "guard": {}, "d_sum": 0.0,
                               "ahead_stops": 0, "switches": {}, "lap_times": [], "shipped": []})
        f, v = r["facts"], r["verdict"]
        s["runs"].append(f["run"])
        s[v] += 1
        if v == "invalid":
            continue
        s["valid"] += 1
        for it, val in r["checks"].items():
            if val is False:
                s["item_fail"][it] = s["item_fail"].get(it, 0) + 1
        if f.get("coverage_truth") is not None:
            s["covers"].append(f["coverage_truth"])
        g = f.get("min_gap_mm")
        if g is not None:
            s["min_gap_mm"] = g if s["min_gap_mm"] is None else min(s["min_gap_mm"], g)
        rg = f.get("rotate_guard") or {}
        for kind, n in (rg.get("by_kind") or {}).items():
            s["guard"][kind] = s["guard"].get(kind, 0) + n
        s["d_sum"] = round(s["d_sum"] + (rg.get("d_sum") or 0.0), 4)
        s["ahead_stops"] += sum((f.get("ahead_stops") or {}).values())
        for kk, n in (f.get("switches") or {}).items():
            s["switches"][kk] = s["switches"].get(kk, 0) + n
        if f.get("lap_time") is not None:
            s["lap_times"].append(f["lap_time"])
        s["shipped"].append(f.get("n_shipped"))
    return out


def cell_verdicts(stats, stopped=()):
    """{칸: (판정, 까닭)}. 판정은 pass / fail / undetermined."""
    out = {}
    for k, s in stats.items():
        why = []
        if s["valid"] == 0:
            out[k] = ("undetermined", "no valid run")
            continue
        verdict = "pass"
        if s["fail"]:
            verdict, why = "fail", [f"{s['fail']} failed runs {s['item_fail']}"]
        elif s["undetermined"]:
            verdict, why = "undetermined", [f"{s['undetermined']} undetermined runs"]
        if k in stopped:
            verdict = "fail"
            why.append("stopped early (same item failed in two runs)")
        elif k.endswith("_new") and s["valid"] < MIN_VALID and verdict == "pass":
            verdict = "undetermined"
            why.append(f"only {s['valid']} valid runs (< {MIN_VALID})")
        if k == "lap_new":
            for ref in ("lap_off", "lap_main"):
                mine, other = s["covers"], stats.get(ref, {}).get("covers", [])
                if len(mine) < 2 or len(other) < 2:
                    why.append(f"coverage vs {ref}: undetermined ({len(mine)} / {len(other)} runs)")
                    if verdict == "pass":
                        verdict = "undetermined"
                    continue
                d = mean(mine) - mean(other)
                ok = d >= -COVER_TOL
                why.append(f"coverage vs {ref}: {mean(mine):.4f} - {mean(other):.4f} = {d:+.4f} "
                           f"({'ok' if ok else 'short'}, tol {COVER_TOL})")
                if not ok:
                    verdict = "fail"
        out[k] = (verdict, "; ".join(why))
    return out


def markdown(stats, verdicts):
    lines = ["| 칸 | 판정 | 유효 / 전체 | 합격 · 불합격 · 판정 못 함 · 무효 | 깨진 항목 | 최소 몸 틈 mm | 덮음 평균 | 까닭 |",
             "|---|---|---|---|---|---|---|---|"]
    for k in sorted(stats):
        s = stats[k]
        v, why = verdicts[k]
        cov = mean(s["covers"])
        lines.append(f"| `{k}` | {v} | {s['valid']} / {len(s['runs'])} | {s['pass']} · {s['fail']} · "
                     f"{s['undetermined']} · {s['invalid']} | {s['item_fail'] or '-'} | {s['min_gap_mm']} | "
                     f"{'-' if cov is None else f'{cov:.4f}'} | {why or '-'} |")
    lines += ["", "| 칸 | ROTATE_GUARD kind별 | 옮긴 거리 합 m | AHEAD_STOP | " + " | ".join(SWITCH_KEYS) + " |",
              "|---|---|---|---|" + "---|" * len(SWITCH_KEYS)]
    for k in sorted(stats):
        s = stats[k]
        sw = " | ".join(str(s["switches"].get(x, 0)) for x in SWITCH_KEYS)
        lines.append(f"| `{k}` | {s['guard'] or '-'} | {s['d_sum']} | {s['ahead_stops']} | {sw} |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+", type=Path)
    ap.add_argument("--stops", type=Path, help="STOP_<칸> 표지가 있는 판 폴더")
    a = ap.parse_args()
    stats = cell_stats(load(a.files))
    stopped = set()
    if a.stops:
        stopped = {p.name[len("STOP_"):] for p in a.stops.glob("STOP_*") if p.name != "STOP_ALL"}
    print(markdown(stats, cell_verdicts(stats, stopped)))


if __name__ == "__main__":
    main()
