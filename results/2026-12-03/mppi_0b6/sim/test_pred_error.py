"""pred_error.py 시험: 예측 오차 계산."""
import math

import pytest

import pred_error as pe


def spin(w=1.0, n=40, dt=0.02, lag=0.0):
    """제자리에서 w로 도는 odom. rx = 머리 시각 + lag."""
    return [(i * dt + lag, i * dt, 0.0, 0.0, pe.wrap(w * i * dt), w) for i in range(n)]


def test_a_perfect_prediction_has_zero_error_and_no_prediction_lags_by_the_horizon():
    odom = spin()
    t1 = 0.25 + 0.055
    rows, dropped = pe.errors([(0.25, t1, 0.0, 0.0, 1.0 * t1)], odom)
    assert dropped == 0 and len(rows) == 1
    r = rows[0]
    assert r["yaw_pred"] == pytest.approx(0.0, abs=1e-9)
    assert r["horizon"] == pytest.approx(t1 - 0.24)
    assert r["yaw_none"] == pytest.approx(-(t1 - 0.24))
    assert r["w_now"] == 1.0


def test_the_pose_in_hand_is_the_last_odom_received_not_the_last_stamped():
    odom = spin(lag=0.03)
    rows, _ = pe.errors([(0.25, 0.30, 0.0, 0.0, 0.30)], odom)
    assert rows[0]["yaw_none"] == pytest.approx(0.22 - 0.30)


def test_yaw_error_wraps_across_pi():
    odom = spin(w=10.0, n=60)
    t1 = 0.32
    rows, _ = pe.errors([(0.30, t1, 0.0, 0.0, pe.wrap(10.0 * t1 + 0.1))], odom)
    assert rows[0]["yaw_pred"] == pytest.approx(0.1)


def test_position_error_is_the_distance_to_the_real_pose_at_t1():
    odom = [(i * 0.02, i * 0.02, 0.1 * i * 0.02, 0.0, 0.0, 0.0) for i in range(40)]
    rows, _ = pe.errors([(0.20, 0.26, 0.026 + 0.003, 0.004, 0.0)], odom)
    assert rows[0]["pos_pred"] == pytest.approx(0.005)
    assert rows[0]["pos_none"] == pytest.approx(0.006)


def test_predictions_outside_the_odom_record_are_dropped_and_counted():
    odom = spin(n=10)
    rows, dropped = pe.errors([(0.1, 5.0, 0.0, 0.0, 0.0), (-1.0, 0.05, 0.0, 0.0, 0.0)], odom)
    assert rows == [] and dropped == 2


def test_summary_splits_turning_predictions():
    rows = [{"horizon": 0.07, "w_now": 0.8, "yaw_pred": 0.01, "yaw_none": -0.05, "pos_pred": 0.001, "pos_none": 0.002},
            {"horizon": 0.07, "w_now": 0.0, "yaw_pred": 0.0, "yaw_none": 0.0, "pos_pred": 0.002, "pos_none": 0.008}]
    s = pe.summarize(rows, 3)
    assert s["n"] == 2 and s["dropped"] == 3 and s["turning"]["n"] == 1
    assert s["turning"]["yaw_none"]["p50"] == pytest.approx(0.05)
    assert math.isclose(s["all"]["pos_none"]["p95"], 0.008)
