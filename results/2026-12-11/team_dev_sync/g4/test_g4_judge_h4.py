"""g4_judge.py run h4 시험(ROS 없이). python3 -m pytest -q test_g4_judge_h4.py

12-12 11:45 사용자 지시: 시간 항목은 판정만 하고 멈춤 셈에서 빼되(TIME_NO_STOP), 청소 로봇이 O_IN 앞에
191.6 s를 넘게 서면 막힘으로 센다. 막힘은 시간 항목이 아니므로 같은 실패 두 번 멈춤과 병합 조건에 든다.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import g4_judge  # noqa: E402
import h4_merge_gate  # noqa: E402

ITEMS = {"orders_8_of_8": True, "clean_stuck_sum_0": True, "cleaner_o_in_sum_le_274.5": True,
         "wall_shelf_gap_over_0": True, "whole_run_touch_0": True, "all_robots_idle": True,
         "pode_fsm_deaths_0": True}


def run_dir(tmp_path, o_in):
    d = tmp_path / "1_on"
    d.mkdir()
    (d / "DONE").write_text("x")
    (d / "run_meta.txt").write_text("[1_on] start 2026-12-12T13:00:00+09:00 full build=/b domain=87 partition=p\n")
    (d / "judge_one.jsonl").write_text(json.dumps({"run": "1_on", "cleaner_o_in_s": o_in}) + "\n"
                                       + json.dumps({"summary": True, "verdict": "pass", "items": ITEMS}) + "\n")
    (d / "dock.json").write_text(json.dumps({"verdict": "PASS", "items": {"D1 x": True}}))
    return d


def test_under_the_time_limit_has_no_reason(tmp_path):
    assert g4_judge.run_h4(run_dir(tmp_path, 90.0), "87")["reasons"] == []


def test_over_95_8_is_only_a_time_item(tmp_path):
    r = g4_judge.run_h4(run_dir(tmp_path, 150.0), "87")["reasons"]
    assert r == ["time:cleaner_o_in_s>95.8"]
    assert all(h4_merge_gate.is_time(k) for k in r)


def test_over_191_6_also_counts_as_blocked_and_is_not_a_time_item(tmp_path):
    r = g4_judge.run_h4(run_dir(tmp_path, 191.7), "87")["reasons"]
    assert "time:cleaner_o_in_s>95.8" in r
    assert "h4:cleaner_o_in_blocked_gt_191.6" in r
    assert not h4_merge_gate.is_time("h4:cleaner_o_in_blocked_gt_191.6")


def test_exactly_191_6_is_not_blocked(tmp_path):
    r = g4_judge.run_h4(run_dir(tmp_path, 191.6), "87")["reasons"]
    assert "h4:cleaner_o_in_blocked_gt_191.6" not in r
