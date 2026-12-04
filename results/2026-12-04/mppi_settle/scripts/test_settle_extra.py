"""settle_extra 순수 함수 시험(ROS 없이)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import settle_extra as se  # noqa: E402


def test_w_before_takes_sample_at_or_before():
    ts, ws = [0.0, 0.1, 0.2], [0.8, -0.6, 0.4]
    assert se.w_before(ts, ws, -0.01) is None
    assert se.w_before(ts, ws, 0.1) == 0.6
    assert se.w_before(ts, ws, 0.15) == 0.6


def test_run_decel_from_odom_between_first_settle_and_next_command():
    # rot 두 개 뒤 정착 넷(0.05 s 간격), 다음 명령 0.30
    cmd = [(0.0, 0.0, 0.8), (0.05, 0.0, 0.8), (0.10, 0.0, 0.7), (0.15, 0.0, 0.6), (0.20, 0.0, 0.5),
           (0.25, 0.0, 0.4), (0.30, 0.1, 0.1)]
    labels = ["rot", "rot", "settle", "settle", "settle", "settle", "mppi"]
    ts = [0.0, 0.1, 0.2, 0.3]
    ws = [0.8, 0.7, 0.5, 0.3]
    d, skipped = se.run_decels(cmd, labels, ts, ws)
    assert skipped == 0
    assert math.isclose(d[0], (0.7 - 0.3) / 0.2)


def test_short_or_sparse_runs_are_skipped():
    cmd = [(0.0, 0.0, 0.8), (0.05, 0.0, 0.7), (0.10, 0.1, 0.1)]
    labels = ["rot", "settle", "mppi"]
    d, skipped = se.run_decels(cmd, labels, [0.0, 0.2], [0.8, 0.3])
    assert d == [] and skipped == 1


def test_stall_window_far_from_goal_and_blocked_window():
    truth = [(t * 0.5, 0.5, 0.36) for t in range(30)]  # 14.5 s 그대로
    w = se.stall_window(truth, (0.64, 0.24), 10.0, 0.05, 0.05)
    assert w == (0.0, 14.5)
    assert se.stall_window(truth, (0.5, 0.36), 10.0, 0.05, 0.05) is None  # goal 안
    assert se.blocked_window(truth, 10.0, 0.05) == (0.0, 10.0)
