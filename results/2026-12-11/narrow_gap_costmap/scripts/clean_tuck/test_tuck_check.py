"""tuck_check.py 시험(ROS 없이). python3 -m pytest -q test_tuck_check.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tuck_check as tc  # noqa: E402


def out(*why):
    return json.dumps({"run": "1_tuck", "invalid": list(why)})


def test_reasons_become_kinds_and_name_a_broken_check():
    assert tc.reasons(out("real-time factor 0.85 (< 0.9 or missing)"), 3) == {"rtf"}
    assert tc.reasons(out("real-time factor None (< 0.9 or missing)"), 3) == {"rtf"}  # 없음과 낮음은 같은 종류
    assert tc.reasons(out("MEMSTOP"), 3) == {"memstop"}
    assert tc.reasons(out("no fleet_record.jsonl"), 3) == {"fleet_record 없음"}
    assert tc.reasons(out("something new 12"), 3) == {"something new #"}  # 모르는 까닭은 숫자만 뺀다
    # 알려진 종류는 h4_judge.invalid가 내는 꼴 그대로만 묶는다(판 전 검토 뒤 고침, 셋째)
    assert tc.reasons(out("MEMSTOPPED x"), 3) == {"MEMSTOPPED x"}
    assert tc.reasons(out("no fleet_record.jsonl.bak"), 3) == {"no fleet_record.jsonl.bak"}
    assert tc.reasons(out("real-time factor drift 3"), 3) == {"real-time factor drift #"}
    assert tc.reasons(out(), 0) == set()
    assert tc.reasons("", 1) == {tc.CHECK_FAILED}  # 검사 도구가 죽음
    assert tc.reasons("Traceback ...", 3) == {tc.CHECK_FAILED}  # JSON 아님
    assert tc.reasons(out(), 3) == {tc.CHECK_FAILED}  # 무효라면서 까닭 없음


def test_one_shared_kind_is_the_same_failure():
    first = tc.reasons(out("MEMSTOP", "real-time factor 0.85 (< 0.9 or missing)"), 3)
    assert tc.same_failure(first, tc.reasons(out("MEMSTOP"), 3))
    assert tc.same_failure(first, tc.reasons(out("real-time factor None (< 0.9 or missing)"), 3))
    assert not tc.same_failure({"memstop"}, {"fleet_record 없음"})
    assert tc.same_failure({tc.CHECK_FAILED}, tc.reasons("", 1))
    assert not tc.same_failure(set(), {"memstop"})


def test_cli_prints_kinds_and_compares(capsys):
    assert tc.main(["reasons", "3", out("MEMSTOP", "real-time factor 0.8 (< 0.9 or missing)")]) == 0
    printed = capsys.readouterr().out.strip()
    assert printed == "memstop|rtf"
    assert tc.main(["same", printed, "memstop"]) == 0
    assert tc.main(["same", printed, "fleet_record 없음"]) == 1
    assert tc.main(["same", "", "memstop"]) == 1
    assert tc.main(["same", "memstop"]) == 2  # 인자가 틀리면 0 · 1이 아닌 끝 코드(실행기는 멈춘다)
