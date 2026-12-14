# 판정 줄 순서(criteria.md 3절): 판 수 → 깨끗한 조각 수 → 회전 조각
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import eta_mppi as M  # noqa: E402


def test_fewer_than_three_runs_keeps_the_undetermined_line():
    base = "UNDETERMINED: only 2 usable run(s), the criteria need 3 or more"
    assert M.verdict_line(base, 2, 10, 0) == base


def test_fewer_than_thirty_clean_legs_is_unmeasured():
    assert M.verdict_line("KEEP 1.0 / 1.0 / 0.05: x", 3, 29, 9).startswith("UNMEASURED: clean nav_goal legs 29 < 30")


def test_thirty_clean_legs_is_judged():
    assert M.verdict_line("KEEP 1.0 / 1.0 / 0.05: x", 3, 30, 5) == "KEEP 1.0 / 1.0 / 0.05: x"


def test_too_few_turn_legs_is_noted():
    line = M.verdict_line("CHANGE to 0.9 / 1.0 / 0.05: y", 3, 40, 4)
    assert line.startswith("CHANGE to 0.9 / 1.0 / 0.05: y") and "nav_turn_rps not measured" in line


def test_parse_run_splits_at_the_last_at():
    name, rec, code = M.parse_run("s3=/a/b@c/rec.jsonl@/src/x")
    assert (name, str(rec), str(code)) == ("s3", "/a/b@c/rec.jsonl", "/src/x")
