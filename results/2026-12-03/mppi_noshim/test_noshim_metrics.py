import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import noshim_metrics as nm  # noqa: E402

HZ = 50.0


def spin(t0, yaw0, w, dur, x=0.0, y=0.0):
    n = int(round(dur * HZ))
    return [[t0 + k / HZ, x, y, nm.wrap(yaw0 + w * k / HZ)] for k in range(1, n + 1)]


def still(t0, yaw, dur, x=0.0, y=0.0):
    return spin(t0, yaw, 0.0, dur, x, y)


# ---- 회전 조각 ----
def test_one_half_turn_in_place_is_one_big_segment():
    truth = [[0.0, 0, 0, 0.0]] + spin(0.0, 0.0, 1.0, math.pi)
    [seg] = nm.turn_segments(truth)
    assert seg["sign"] == 1 and seg["dyaw"] == pytest.approx(math.pi, abs=0.03)
    assert seg["t1"] - seg["t0"] == pytest.approx(math.pi, abs=0.03)


def test_a_short_pause_joins_but_a_long_pause_splits():
    a = [[0.0, 0, 0, 0.0]] + spin(0.0, 0.0, 1.0, 1.0)
    short = a + still(1.0, 1.0, 0.1) + spin(1.1, 1.0, 1.0, 1.0)
    assert len(nm.turn_segments(short)) == 1
    long = a + still(1.0, 1.0, 0.3) + spin(1.3, 1.0, 1.0, 1.0)
    assert len(nm.turn_segments(long)) == 2


def test_opposite_turns_are_not_joined():
    truth = [[0.0, 0, 0, 0.0]] + spin(0.0, 0.0, 1.0, 1.0) + spin(1.0, 1.0, -1.0, 0.1) + spin(1.1, 0.9, 1.0, 1.0)
    assert [s["sign"] for s in nm.turn_segments(truth)] == [1, -1, 1]


def test_turns_across_pi_unwrap():
    truth = [[0.0, 0, 0, 3.0]] + spin(0.0, 3.0, 1.0, 2.0)
    [seg] = nm.turn_segments(truth)
    assert seg["dyaw"] == pytest.approx(2.0, abs=0.03)


# ---- 경로 방향 ----
def test_path_direction_looks_0_10_m_ahead_from_the_nearest_point():
    path = [[0.03 * k, 0.0] for k in range(10)] + [[0.27, 0.03 * k] for k in range(1, 10)]
    assert nm.path_dir_ahead(path, 0.0, 0.01) == pytest.approx(0.0)
    # 0.21 m 점에서 경로를 따라 0.10 m 넘게 가면 꺾인 뒤 (0.27, 0.06)
    assert nm.path_dir_ahead(path, 0.21, 0.0) == pytest.approx(math.pi / 4)
    assert nm.path_dir_ahead(path, 0.27, 0.27) is None  # 마지막 점
    assert nm.path_dir_ahead([[0, 0]], 0, 0) is None


# ---- 지나침 ----
class P:
    def __init__(self, path):
        self.path = path

    def at(self, t):
        return self.path


def test_overshoot_measures_how_far_past_the_path_direction():
    up = [[1.0, 0.02 * k] for k in range(40)]  # 경로 +y 방향(π/2)
    over = 0.1
    truth = [[0.0, 1.0, 0.0, 0.0]] + spin(0.0, 0.0, 1.0, math.pi / 2 + over, 1.0) + still(
        math.pi / 2 + over, math.pi / 2 + over, 0.1, 1.0)
    end = truth[-1][0]
    truth += spin(end, math.pi / 2 + over, -0.5, 0.2, 1.0) + still(end + 0.2, math.pi / 2, 1.0, 1.0)
    segs = nm.turn_segments(truth)
    [o] = nm.turn_overshoots(truth, segs, P(up), (5.0, 5.0, 0.0))
    assert o == pytest.approx(math.degrees(over), abs=1.5)


def test_a_turn_that_stops_short_has_no_overshoot():
    a = 1.8  # 경로 방향
    line = [[1.0 + 0.02 * k * math.cos(a), 0.02 * k * math.sin(a)] for k in range(40)]
    truth = [[0.0, 1.0, 0.0, 0.0]] + spin(0.0, 0.0, 1.0, 1.65, 1.0) + still(1.7, 1.65, 1.0, 1.0)
    assert nm.turn_overshoots(truth, nm.turn_segments(truth), P(line), (5.0, 5.0, 0.0)) == [0.0]


def test_near_the_goal_the_goal_yaw_is_the_target():
    truth = [[0.0, 0.0, 0.0, 0.0]] + spin(0.0, 0.0, -1.0, 2.0) + still(2.0, -2.0, 1.0)
    # goal yaw −1.8: −2.0까지 돌았으니 0.2 rad 지나침. 경로는 쓰지 않는다
    [o] = nm.turn_overshoots(truth, nm.turn_segments(truth), P(None), (0.05, 0.0, -1.8))
    assert o == pytest.approx(math.degrees(0.2), abs=1.5)


def test_unknown_target_is_none():
    truth = [[0.0, 1.0, 0.0, 0.0]] + spin(0.0, 0.0, 1.0, 2.0, 1.0)
    assert nm.turn_overshoots(truth, nm.turn_segments(truth), P(None), (5.0, 5.0, 0.0)) == [None]


# ---- 방향 어긋남 ----
def test_heading_error_counts_alternating_sides_in_the_middle_only():
    path = [[0.01 * k, 0.0] for k in range(101)]
    truth, t = [], 0.0
    yaws = [1.5] * 10 + [0.3] * 20 + [-0.3] * 20 + [0.0] * 10 + [0.3] * 20 + [2.0] * 10
    x = 0.0
    for i, yaw in enumerate(yaws):
        if 10 <= i < 80:
            x += 0.01
        truth.append([t, x, 0.0, yaw])
        t += 0.1
    # 출발 토막(첫 10개, 0.03 m 전)과 끝 토막(goal 0.10 m 안)의 큰 오차는 빠진다
    he = nm.heading_errors(truth, P(path), (0.75, 0.0))
    errs = [e for _, e, _ in he]
    assert max(abs(e) for e in errs) == pytest.approx(0.3)
    assert nm.sign_flips(errs) == 2
    assert sum(dt for _, e, dt in he if abs(e) > nm.ERR_TH) == pytest.approx(5.2, abs=0.21)


def test_sign_flips_ignore_the_dead_band():
    assert nm.sign_flips([0.3, 0.1, -0.1, 0.3, -0.2, 0.26]) == 0
    assert nm.sign_flips([0.3, -0.3, 0.0, 0.3, -0.26]) == 3


def test_paths_fall_back_to_plan_until_the_first_kept_path():
    p = nm.Paths({"plans": [[1.0, "plan1"], [3.0, "plan3"]], "kept": [[2.0, "kept2"]]})
    assert (p.at(0.5), p.at(1.5), p.at(2.5), p.at(3.5)) == (None, "plan1", "kept2", "kept2")
    assert nm.Paths({"plans": [[1.0, "plan1"]]}).at(2.0) == "plan1"


def test_leg_noshim_keeps_only_this_controllers_compute():
    rec = {"t_start": 0.0, "t_end": 10.0, "controller": "A", "goal": {"x": 5.0, "y": 0.0, "yaw_deg": 0.0},
           "truth": [[0.0, 0.0, 0.0, 0.0], [1.0, 0.1, 0.0, 0.0]], "kept": [[0.0, [[0, 0], [1, 0]]]],
           "compute": [[0.5, "A", 1.0], [0.6, "B", 9.0], [11.0, "A", 5.0], [0.7, "A", 2.0]]}
    out = nm.leg_noshim(rec)
    assert out["compute_ms"] == [1.0, 2.0] and out["big_turn_n"] == 0 and out["err_flips"] == 0
