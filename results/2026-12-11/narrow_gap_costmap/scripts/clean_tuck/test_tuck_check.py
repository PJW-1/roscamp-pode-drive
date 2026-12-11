"""tuck_check.py 시험(ROS 없이). python3 -m pytest -q test_tuck_check.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tuck_check as tc  # noqa: E402


def out(*why):
    return json.dumps({"run": "1_tuck", "invalid": list(why)})


def test_reasons_drop_numbers_and_name_a_broken_check():
    assert tc.reasons(out("real-time factor 0.85 (< 0.9 or missing)"), 3) == {"real-time factor # (< # or missing)"}
    assert tc.reasons(out(), 0) == set()
    assert tc.reasons("", 1) == {tc.CHECK_FAILED}  # 검사 도구가 죽음
    assert tc.reasons("Traceback ...", 3) == {tc.CHECK_FAILED}  # JSON 아님
    assert tc.reasons(out(), 3) == {tc.CHECK_FAILED}  # 무효라면서 까닭 없음


def test_one_shared_reason_is_the_same_failure():
    first = tc.reasons(out("MEMSTOP", "real-time factor 0.85 (< 0.9 or missing)"), 3)
    second = tc.reasons(out("MEMSTOP"), 3)
    assert tc.same_failure(first, second)
    assert not tc.same_failure({"MEMSTOP"}, {"no fleet_record.jsonl"})
    assert tc.same_failure({tc.CHECK_FAILED}, tc.reasons("", 1))
    assert not tc.same_failure(set(), {"MEMSTOP"})


def test_cli_prints_reasons_and_compares(capsys):
    assert tc.main(["reasons", "3", out("MEMSTOP", "real-time factor 0.8 (< 0.9 or missing)")]) == 0
    printed = capsys.readouterr().out.strip()
    assert printed == "MEMSTOP|real-time factor # (< # or missing)"
    assert tc.main(["same", printed, "MEMSTOP"]) == 0
    assert tc.main(["same", printed, "no fleet_record.jsonl"]) == 1
    assert tc.main(["same", "", "MEMSTOP"]) == 1
