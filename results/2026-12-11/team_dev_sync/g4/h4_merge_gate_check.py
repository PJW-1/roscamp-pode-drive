"""h4_merge_gate.py를 가짜 결과 폴더들로 확인한다. 인자: 아직 없는 새 폴더. BAD 줄이 없어야 한다."""
import json
import subprocess
import sys
from pathlib import Path

G = str(Path(__file__).with_name("h4_merge_gate.py"))
base = Path(sys.argv[1])
base.mkdir(parents=True, exist_ok=False)
ok_items = {"contact_0_in_meetings": True, "meeting_gap_over_0.034": True, "orders_8_of_8": True,
            "clean_stuck_sum_0": True, "cleaner_o_in_sum_le_274.5": True, "wall_shelf_gap_over_0": True,
            "whole_run_touch_0": True, "all_robots_idle": True, "pode_fsm_deaths_0": True}


BAD = []


def mk(name, runs, items=ok_items, nruns=3, want=None):
    r = base / name
    r.mkdir()
    for i, j in enumerate(runs, 1):
        if j is None:
            continue
        d = r / "h4" / f"{i}_on"
        d.mkdir(parents=True)
        (d / "g4_run.json").write_text(json.dumps(j))
    if items is not None:
        (r / "h4_judge_all.jsonl").write_text(
            json.dumps({"x": 1}) + "\n" + json.dumps({"summary": True, "runs": nruns, "items": items}) + "\n")
    p = subprocess.run([sys.executable, G, str(r)], capture_output=True, text=True)
    got = {0: "PASS", 4: "FAIL", 3: "UNDETERMINED"}.get(p.returncode, f"rc{p.returncode}")
    mark = "ok " if got == want else "BAD"
    if got != want:
        BAD.append(name)
    print(f"{mark} {name:9s} want={want:12s} got={got:12s} {p.stdout.strip()}")


good = {"reasons": [], "undetermined": None}
tm = {"reasons": ["time:cleaner_o_in_s>95.8"], "undetermined": None}
mk("pass", [good, good, good], want="PASS")
mk("timeonly", [tm, tm, good], {**ok_items, "cleaner_o_in_sum_le_274.5": False}, want="PASS")
mk("dock", [good, {"reasons": ["dock:D2"], "undetermined": None}, good], want="FAIL")
mk("gapfail", [good, {"reasons": ["h4:wall_shelf_gap_over_0"], "undetermined": None}, good],
   {**ok_items, "wall_shelf_gap_over_0": False}, want="FAIL")
mk("undet", [good, {"reasons": [], "undetermined": "no DONE"}, good], want="UNDETERMINED")
mk("missing", [good, good, None], want="UNDETERMINED")
mk("two", [good, good, good], nruns=2, want="UNDETERMINED")
mk("nullitem", [good, good, good], {**ok_items, "whole_run_touch_0": None}, want="UNDETERMINED")
mk("noall", [good, good, good], items=None, want="UNDETERMINED")
mk("failund", [good, {"reasons": ["h4:orders_8_of_8"], "undetermined": "x"}, good], want="FAIL")
mk("timenull", [good, good, good], {**ok_items, "cleaner_o_in_sum_le_274.5": None}, want="UNDETERMINED")
mk("emptyrun", [good, {}, good], want="UNDETERMINED")
mk("noreason", [good, {"undetermined": None}, good], want="UNDETERMINED")
mk("fewitems", [good, good, good], {"cleaner_o_in_sum_le_274.5": True}, want="UNDETERMINED")
mk("dropitem", [good, good, good], {k: v for k, v in ok_items.items() if k != "wall_shelf_gap_over_0"}, want="UNDETERMINED")
mk("undfalse", [good, {"reasons": [], "undetermined": False}, good], want="UNDETERMINED")
mk("undzero", [good, {"reasons": [], "undetermined": 0}, good], want="UNDETERMINED")
mk("undempty", [good, {"reasons": [], "undetermined": ""}, good], want="UNDETERMINED")
mk("dock_noun", [good, {"reasons": ["dock:D2"]}, good], want="FAIL")
mk("badreason", [good, {"reasons": [3], "undetermined": None}, good], want="UNDETERMINED")
r = base / "nosummary"
r.mkdir()
for i in (1, 2, 3):
    d = r / "h4" / f"{i}_on"
    d.mkdir(parents=True)
    (d / "g4_run.json").write_text(json.dumps(good))
(r / "h4_judge_all.jsonl").write_text(json.dumps({"runs": 3, "items": ok_items}) + "\n")
p = subprocess.run([sys.executable, G, str(r)], capture_output=True, text=True)
got = {0: "PASS", 4: "FAIL", 3: "UNDETERMINED"}.get(p.returncode)
print(("ok " if got == "UNDETERMINED" else "BAD") + f" nosummary want=UNDETERMINED got={got} {p.stdout.strip()}")
if got != "UNDETERMINED":
    BAD.append("nosummary")
print("BAD cases:", BAD)
sys.exit(1 if BAD else 0)
