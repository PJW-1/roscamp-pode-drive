#!/usr/bin/env python3
"""README 0.12 (user 12-12 21:40, B): verdicts of the six extra Gazebo runs on release/demo-1214b.

  b_judge.py run <variant> <raw.json> <run dir>   one run: raw.json is `rel_gz_judge.py run` output for that run
  b_judge.py final <root> [--json <file>]          the three scenes (two runs each) and the E line

Variants (README 0.12):
  r5def  R5 as in 0.9 (sim default dock_front true): judge_gz six items + dock D1-D3, unchanged.
  r5df0  R5 with dock_front false (Monday real setting): 0.9 items, except D1 (every WORK/OUTBOUND DOCKED comes
         from its front spot) cannot hold when the front spot is switched off. D1 is replaced by its check of the
         setting: no DOCK_FRONT row at all in events.csv (with or without a source), and the run folder shows
         the params copy differs only in dock_front true->false. D1's other part (every dock event has a
         source, dock_check no_source == 0) stays. D2, D3 and the six judge_gz items stay.
  r6pk0  R6 with cleaner_plan_keep:=false (Monday real setting): h4_judge eight functional items + D1-D3, unchanged.

A run is UNDETERMINED if the raw verdict is undetermined, FAIL if it has a reason, otherwise PASS.
A scene is PASS only if both runs are PASS, FAIL if any run is FAIL, otherwise UNDETERMINED.
Exit codes: run 0 written; final 0 all three scenes PASS, 4 a scene FAILs, 3 otherwise; 2 usage or input error.
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

VARIANTS = ("r5df0", "r6pk0", "r5def")   # run order (README 0.12): the two E runs first
E_VARIANTS = ("r5df0", "r6pk0")          # 21:40 E: "② 써도 됨" needs these two scenes PASS (and A)
RUNS = (1, 2)
DF0_DIFF_LINE = "params diff {'dock_front': (True, False)}"


def count_dock_front(events: Path):
    """DOCK_FRONT rows in events.csv, with or without a source; None if the file cannot be read."""
    try:
        with events.open(encoding="utf-8", newline="") as f:
            return sum(1 for r in csv.DictReader(f) if (r.get("code") or "") == "DOCK_FRONT")
    except (OSError, csv.Error):
        return None


def verdict_of(out: dict) -> str:
    if out.get("undetermined"):
        return "UNDETERMINED"
    return "FAIL" if out.get("reasons") else "PASS"


def judge_run(variant: str, raw: dict, run_dir: Path) -> dict:
    if variant not in VARIANTS:
        raise ValueError(f"unknown variant {variant}")
    out = {"variant": variant, "reasons": list(raw.get("reasons") or []),
           "undetermined": raw.get("undetermined"), "record": dict(raw.get("record") or {})}
    if variant == "r5df0":
        out["record"]["d1_raw"] = "dock:D1" not in out["reasons"]
        out["reasons"] = [r for r in out["reasons"] if r != "dock:D1"]
        # D1 also asked that every dock event has a source (dock_check no_source == 0): keep that part.
        no_source = (out["record"].get("dock") or {}).get("no_source")
        if not isinstance(no_source, int):
            out["undetermined"] = out["undetermined"] or "dock record has no no_source count"
        elif no_source > 0:
            out["reasons"].append("df0:dock_event_without_source")
        # Count DOCK_FRONT in events.csv itself: dock_check skips events without a source before counting fronts.
        fronts = count_dock_front(run_dir / "events.csv")
        out["record"]["dock_front_events"] = fronts
        if fronts is None:
            out["undetermined"] = out["undetermined"] or "no readable events.csv to count DOCK_FRONT"
        elif fronts > 0:
            out["reasons"].append("df0:dock_front_event_seen")
        check = run_dir / "params_check.txt"
        text = check.read_text(encoding="utf-8", errors="replace") if check.is_file() else ""
        if DF0_DIFF_LINE not in text:
            out["undetermined"] = out["undetermined"] or "params_check.txt does not show dock_front true->false only"
    out["verdict"] = verdict_of(out)
    return out


def scene_of(runs: list) -> str:
    vs = [r.get("verdict") if isinstance(r, dict) else None for r in runs]
    if "FAIL" in vs:
        return "FAIL"
    if len(vs) == len(RUNS) and all(v == "PASS" for v in vs):
        return "PASS"
    return "UNDETERMINED"


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def final(root: Path) -> dict:
    scenes = {}
    for v in VARIANTS:
        runs = [load(root / f"{v}_run{i}.json") for i in RUNS]
        scenes[v] = {"verdict": scene_of(runs),
                     "runs": [{"run": i, "verdict": (r or {}).get("verdict", "MISSING"),
                               "reasons": (r or {}).get("reasons"), "undetermined": (r or {}).get("undetermined")}
                              for i, r in zip(RUNS, runs)]}
    e_ok = all(scenes[v]["verdict"] == "PASS" for v in E_VARIANTS)
    return {"scenes": scenes, "e_b_part_pass": e_ok}


def main(argv: list) -> int:
    if len(argv) >= 4 and argv[0] == "run":
        raw = load(Path(argv[2]))
        if not isinstance(raw, dict):
            print(f"cannot read {argv[2]}", file=sys.stderr)
            return 2
        try:
            out = judge_run(argv[1], raw, Path(argv[3]))
        except ValueError as e:
            print(e, file=sys.stderr)
            return 2
        print(json.dumps(out, ensure_ascii=False))
        return 0
    if len(argv) >= 2 and argv[0] == "final":
        res = final(Path(argv[1]))
        if len(argv) >= 4 and argv[2] == "--json":
            Path(argv[3]).write_text(json.dumps(res, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        for v, s in res["scenes"].items():
            print(v, s["verdict"], " | ".join(f"run{r['run']} {r['verdict']} {r['reasons'] or ''}"
                                               f"{' ' + str(r['undetermined']) if r['undetermined'] else ''}"
                                               for r in s["runs"]))
        print("E (B part: r5df0 and r6pk0 both PASS):", "yes" if res["e_b_part_pass"] else "no")
        vs = [s["verdict"] for s in res["scenes"].values()]
        return 0 if all(v == "PASS" for v in vs) else 4 if "FAIL" in vs else 3
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
