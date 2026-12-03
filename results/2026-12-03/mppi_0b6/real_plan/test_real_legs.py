"""real_legs.py 시험(bag 없이, 가짜 메시지로).
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_real_legs.py
"""
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import real_legs as rl  # noqa: E402


def _st(uuid, status):
    return NS(goal_info=NS(goal_id=NS(uuid=bytes([uuid] * 16))), status=status)


def _arr(*sts):
    return NS(status_list=list(sts))


def test_goal_windows_from_status_arrays():
    msgs = [(1.0, _arr(_st(1, 1))), (1.1, _arr(_st(1, 2))), (5.0, _arr(_st(1, 4))),
            (7.0, _arr(_st(1, 4), _st(2, 2))), (9.5, _arr(_st(1, 4), _st(2, 6)))]
    assert rl.goal_windows(msgs) == [(1.0, 5.0, 4), (7.0, 9.5, 6)]


def test_a_goal_without_an_end_ends_at_none():
    assert rl.goal_windows([(2.0, _arr(_st(3, 2)))]) == [(2.0, None, None)]


ROWS = [{"idx": "0", "controller": "FollowPathGoal", "counted": "0"},
        {"idx": "1", "controller": "FollowPathMPPI", "counted": "1"}]


def test_attach_pairs_rows_and_windows_in_order():
    out = rl.attach(ROWS, [(1.0, 5.0, 4), (7.0, 9.5, 4)])
    assert [(r["controller"], r["t0"], r["t1"]) for r in out] == [
        ("FollowPathGoal", 1.0, 5.0), ("FollowPathMPPI", 7.0, 9.5)]


def test_attach_refuses_a_count_mismatch():
    with pytest.raises(ValueError, match="2 legs.*1 goals"):
        rl.attach(ROWS, [(1.0, 5.0, 4)])


@pytest.mark.parametrize("ctl, counts, ok", [
    ("FollowPathMPPI", {"FollowPathMPPI": 30, "FollowPathMPPI_G": 0}, True),
    ("FollowPathMPPI", {"FollowPathMPPI": 30, "FollowPathMPPI_G": 2}, False),
    ("FollowPathMPPI_G", {"FollowPathMPPI": 0, "FollowPathMPPI_G": 0}, False),
    ("FollowPathGoal", {"FollowPathMPPI": 0, "FollowPathMPPI_G": 0}, True),
    ("FollowPathGoal", {"FollowPathMPPI": 1, "FollowPathMPPI_G": 0}, False)])
def test_selection_ok(ctl, counts, ok):
    assert rl.selection_ok(ctl, counts) is ok


def test_missed_rate_warnings_are_counted_per_window():
    log = "\n".join([
        "[component_container_isolated-5] [WARN] [1733200001.500000000] [pode2.controller_server]:"
        " Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 19.1 Hz.",
        "[component_container_isolated-5] [WARN] [1733200009.000000000] [pode2.controller_server]:"
        " Control loop missed its desired rate of 20.0000 Hz.",
        "[component_container_isolated-5] [WARN] [1733200002.000000000] [pode2.amcl]: other",
    ])
    assert rl.missed_counts(log, [(1733200001.0, 1733200002.0), (1733200003.0, 1733200010.0),
                                  (0.0, 1.0)]) == [1, 1, 0]


def test_rotate_seconds_uses_half_second_odom_cells():
    # 0~1 s 제자리 회전(v 0, w 0.5), 1~2 s 앞으로
    odom = [(t / 10, 0.0, 0.5) for t in range(10)] + [(1 + t / 10, 0.1, 0.0) for t in range(10)]
    assert rl.rotate_seconds(odom, 0.0, 2.0) == pytest.approx(1.0)


def test_summary_per_controller():
    legs = [{"controller": "FollowPathMPPI", "counted": "1", "status": "SUCCEEDED", "cli_s": "14.0",
             "rot_odom_s": 3.0, "mid_reint_cmd_s": 2.0, "stall_far_s": 0.0, "missed": 1,
             "selection_ok": True},
            {"controller": "FollowPathMPPI", "counted": "1", "status": "SUCCEEDED", "cli_s": "16.0",
             "rot_odom_s": 1.0, "mid_reint_cmd_s": 0.0, "stall_far_s": 11.0, "missed": 0,
             "selection_ok": True},
            {"controller": "FollowPathGoal", "counted": "0", "status": "SUCCEEDED", "cli_s": "9.0",
             "rot_odom_s": 1.0, "mid_reint_cmd_s": None, "stall_far_s": 0.0, "missed": 0,
             "selection_ok": True}]
    s = rl.summary(legs)
    assert set(s) == {"FollowPathMPPI"}  # 세지 않는 출발 구간은 뺀다
    m = s["FollowPathMPPI"]
    assert (m["n"], m["succeeded"], m["cli_s_mean"], m["rot_odom_s_sum"]) == (2, 2, 15.0, 4.0)
    assert (m["mid_reint_cmd_s_mean"], m["stall_over_10s"], m["missed"], m["selection_bad"]) == \
        (1.0, 1, 1, 0)
