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


def test_periods_skip_gaps_at_or_over_the_limit():
    assert rc.periods([0.0, 1.07, 2.14, 9.0])[0] is None
    assert rc.periods([0.0, 1.07, 2.14, 9.0], 5.0)[0] == pytest.approx(1.07)
