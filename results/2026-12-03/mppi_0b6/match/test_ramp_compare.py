"""ramp_compare.py의 순수 계산 시험(bag 없이)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ramp_compare as rc  # noqa: E402


def _ramp(acc, t_end=3.0, dt=0.02, cap=1.0, delay=0.0):
    ts = [k * dt for k in range(int(t_end / dt) + 1)]
    return ts, [min(cap, max(0.0, acc * (t - delay))) for t in ts]


def test_first_reach_gives_the_time_the_level_is_first_met_and_none_when_never():
    ts, ws = _ramp(0.5)
    assert rc.first_reach(ts, ws, 0.0, 3.0, 0.5) == pytest.approx(1.0, abs=0.021)
    assert rc.first_reach(ts, ws, 0.0, 0.8, 0.5) is None


def test_ramp_fit_recovers_the_slope_between_the_two_levels():
    ts, ws = _ramp(0.5)
    acc, span = rc.ramp_fit(ts, ws, 0.0, 3.0)
    assert acc == pytest.approx(0.5, rel=0.02)
    assert span[0] == pytest.approx(0.2, abs=0.021) and span[1] == pytest.approx(1.0, abs=0.021)
    assert rc.ramp_fit(ts, ws, 0.0, 0.22)[0] is None  # 표본 3개 미만
    assert rc.ramp_fit(ts, ws, 0.0, 0.9)[0] is None   # 0.5에 닿지 못하면 0.1~0.5 기울기가 아니다


def test_best_lag_finds_the_delay_of_the_response():
    ct = [k * 0.05 for k in range(60)]
    cw = [min(1.0, 0.1 * k) for k in range(60)]
    ot = [k * 0.01 for k in range(340)]
    ow = [rc.step_hold(ct, cw, t - 0.12) for t in ot]
    assert rc.best_lag(ct, cw, ot, ow, 0.0, 2.5) == pytest.approx(0.12, abs=0.011)
    assert rc.best_lag(ct, [1.0] * 60, ot, ow, 0.0, 2.5) is None  # 명령이 상수면 상관이 없다


def test_rotation_row_reads_sign_rise_coast_and_after_command():
    # 왼쪽(−)으로 도는 조각: 명령 −0.1씩 커지다 1.0 s에 넘김, 그 뒤 v 0.05 · w −0.2
    cmd = [(-0.05, 0.05, 0.0)] + [(0.05 * k, 0.0, -min(1.0, 0.1 * (k + 1))) for k in range(20)]
    cmd += [(1.0 + 0.05 * k, 0.05, -0.2) for k in range(10)]
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [k * 0.01 for k in range(-10, 300)]
    ow = [-(min(0.8, 0.8 * t) if t <= 1.0 else max(0.0, 0.8 - 1.6 * (t - 1.0))) if t >= 0 else 0.0 for t in ot]
    yaw, oyaw = 0.0, []
    for k, w in enumerate(ow):
        yaw += w * 0.01 if k else 0.0
        oyaw.append(yaw)
    h = {"t_rot0": 0.0, "t_h": 1.0, "i_rot0": 1, "i_rot_last": 20, "i_h": 21}
    r = rc.rotation_row(h, cmd, ct, cw, ot, ow, oyaw)
    assert r["dur"] == pytest.approx(1.0) and r["w_odom_h"] == pytest.approx(0.8, abs=0.01)
    assert r["rise05_odom"] == pytest.approx(0.625, abs=0.011)
    assert r["acc_odom"] == pytest.approx(0.8, rel=0.03)
    assert r["turn_rot"] == pytest.approx(0.4, abs=0.02)        # 0.5 · 0.8 · 1.0
    assert r["coast_t"] == pytest.approx(0.5, abs=0.011)
    assert r["coast_angle"] == pytest.approx(0.2, abs=0.02)     # 0.5 · 0.8 · 0.5
    assert r["w_cmd_after"] == pytest.approx(0.2)


def test_unwrap_removes_the_jump_at_pi():
    out = rc.unwrap([3.1, -3.1, -3.0])
    assert out[1] == pytest.approx(-3.1 + 2 * math.pi) and out[2] - out[1] == pytest.approx(0.1)


def test_rotation_row_takes_the_sign_at_the_handoff_when_the_robot_was_turning_the_other_way():
    # 오른쪽(+)으로 0.4 돌던 로봇을 closed_loop RotationShim이 0.1씩 줄여 왼쪽(−)으로 돌린다: 첫 명령은 +0.3
    cmd = [(-0.05, 0.05, 0.4)] + [(0.05 * k, 0.0, 0.3 - 0.1 * k) for k in range(12) if k != 3]
    cmd += [(0.6 + 0.05 * k, 0.05, -0.3) for k in range(8)]
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [k * 0.01 for k in range(-10, 200)]
    ow = [0.4 - 2.0 * max(0.0, min(t, 0.6)) for t in ot]
    oyaw = [0.0] * len(ot)
    h = {"t_rot0": 0.0, "t_h": 0.6, "i_rot0": 1, "i_rot_last": 11, "i_h": 12}
    r = rc.rotation_row(h, cmd, ct, cw, ot, ow, oyaw)
    assert r["w_odom_start"] == pytest.approx(-0.4, abs=0.01)   # 넘길 때 도는 쪽이 +이므로 처음은 음수
    assert r["w_odom_h"] == pytest.approx(0.8, abs=0.01)
    assert r["acc_odom"] == pytest.approx(2.0, rel=0.03)
    assert r["gap_cmd_odom"] == pytest.approx(0.1, abs=0.015)   # 부호를 맞춘 명령 − odom


def test_periods_skip_gaps_at_or_over_the_limit():
    assert rc.periods([0.0, 1.07, 2.14, 9.0])[0] is None
    assert rc.periods([0.0, 1.07, 2.14, 9.0], 5.0)[0] == pytest.approx(1.07)


def test_rotation_row_lag_ignores_the_commands_around_the_rotation():
    # 회전 조각 1.5 s 동안 odom은 명령보다 0.10 s 늦다. 앞뒤 주행 명령은 크게 다른 값이다
    cmd = [(-0.10, 0.05, -0.9), (-0.05, 0.05, -0.9)] + [(0.05 * k, 0.0, min(1.0, 0.1 * (k + 1))) for k in range(30)]
    cmd += [(1.5 + 0.05 * k, 0.05, -0.8) for k in range(10)]
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [k * 0.01 for k in range(-20, 260)]
    ow = [rc.step_hold(ct, cw, t - 0.10) if 0.10 <= t <= 1.6 else 0.0 for t in ot]
    h = {"t_rot0": 0.0, "t_h": 1.5, "i_rot0": 2, "i_rot_last": 31, "i_h": 32}
    r = rc.rotation_row(h, cmd, ct, cw, ot, ow, [0.0] * len(ot))
    assert r["lag"] == pytest.approx(0.10, abs=0.011)


def test_rotation_row_after_command_is_weighted_by_how_long_each_command_held():
    cmd = [(-0.05, 0.05, 0.0)] + [(0.05 * k, 0.0, 0.5) for k in range(20)]
    cmd += [(1.0, 0.05, 0.2), (1.25, 0.05, 0.8), (1.5, 0.05, 0.8)]
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [k * 0.01 for k in range(-10, 300)]
    h = {"t_rot0": 0.0, "t_h": 1.0, "i_rot0": 1, "i_rot_last": 20, "i_h": 21}
    r = rc.rotation_row(h, cmd, ct, cw, ot, [0.5] * len(ot), [0.0] * len(ot))
    assert r["w_cmd_after"] == pytest.approx((0.25 * 0.2 + 0.05 * 0.8) / 0.3)


def test_rotation_row_gap_keeps_the_sign_of_a_command_against_the_turn():
    # 넘길 때 도는 쪽(+)으로 odom이 0.1~0.5를 오르는 동안(0.15~0.35 s) 명령은 반대 부호(−0.05)다
    cmd = [(-0.05, 0.05, 0.0)] + [(0.05 * k, 0.0, -0.05 if 3 <= k <= 7 else 0.6) for k in range(20)]
    cmd += [(1.0, 0.05, 0.6)]
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [k * 0.01 for k in range(-10, 200)]
    ow = [min(0.6, max(0.0, 0.1 + 2.0 * (t - 0.15))) for t in ot]
    h = {"t_rot0": 0.0, "t_h": 1.0, "i_rot0": 1, "i_rot_last": 20, "i_h": 21}
    r = rc.rotation_row(h, cmd, ct, cw, ot, ow, [0.0] * len(ot))
    assert r["gap_cmd_odom"] == pytest.approx(-0.05 - 0.3, abs=0.06)   # 크기만 빼면 −0.25가 된다


def test_best_lag_uses_only_samples_inside_the_window():
    # 창 [0, 1.5] 안에서 odom은 명령보다 0.10 s 늦다. 창 뒤의 odom은 0.3 s 늦은 것처럼 보이게 크게 튄다
    ct = [0.05 * k for k in range(31)]
    cw = [min(1.0, 0.1 * (k + 1)) for k in range(30)] + [-0.8]
    ot = [k * 0.01 for k in range(0, 260)]
    ow = [rc.step_hold(ct, cw, t - 0.10) if t <= 1.5 else 5.0 * (t - 1.5) for t in ot]
    assert rc.best_lag(ct, cw, ot, ow, 0.0, 1.5) == pytest.approx(0.10, abs=0.011)
