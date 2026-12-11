"""h4_judge.py 순수 함수 시험(ROS 없이). python3 -m pytest -q test_h4_judge.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import h4_judge  # noqa: E402

PAIRS = {k: {"touch_n": 0, "gap_m": 0.05} for k in h4_judge.TOUCH_PAIRS}


def test_whole_touch_counts_when_every_robot_has_truth():
    t = h4_judge.whole_touch(PAIRS, {"pode1": 9000, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] == 0 and t["truth_missing"] == []


def test_whole_touch_is_unknown_when_a_robot_has_no_truth():
    t = h4_judge.whole_touch(PAIRS, {"pode1": 0, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] is None and t["truth_missing"] == ["pode1"]


def test_whole_touch_is_unknown_when_a_robot_has_only_a_short_burst_of_truth():
    # 한 로봇의 참 자세가 짧은 동안만 있으면 판 전체를 본 것이 아니다
    t = h4_judge.whole_touch(PAIRS, {"pode1": 9000, "pode2": 300, "pode3": 9200})
    assert t["touch_n"] is None and t["truth_missing"] == ["pode2"]


def test_whole_touch_is_unknown_when_a_pair_has_no_value():
    t = h4_judge.whole_touch({**PAIRS, "pode1-pode2": {}}, {"pode1": 9000, "pode2": 9100, "pode3": 9200})
    assert t["touch_n"] is None


def test_thin_truth_lists_robots_below_half_of_the_best():
    assert h4_judge.thin_truth({"pode1": 9000, "pode2": 4400, "pode3": 9200}) == ["pode2"]
    assert h4_judge.thin_truth({"pode1": 9000, "pode2": 4700, "pode3": 9200}) == []
    assert h4_judge.thin_truth({}) == ["pode1", "pode2", "pode3"]
