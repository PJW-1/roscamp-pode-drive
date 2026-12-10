"""replay_pred.py 시험: 파이썬 예측기가 설계 문서 8절의 손 계산 값 · 플러그인 시험 값과 맞는지."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import replay_pred as rp  # noqa: E402


def test_constant_command_one_segment_matches_the_hand_value():
    # 8절 3번: v0 0, 명령 0.1, d 0.05, τ 0.05, 나이 0
    p = rp.Predictor([(-1.0, 0.1, 0.0)], 0.05, 0.05, hold=10.0)
    (x, y, yaw, v, w), unk = p.predict((0, 0, 0, 0, 0), 0.0, 0.05)
    assert not unk
    assert v == pytest.approx(0.063212, abs=1e-6)
    assert x == pytest.approx(0.1 * 0.05 - 0.1 * 0.05 * (1 - math.exp(-1)), abs=2e-6)


def test_rotation_one_segment_matches_the_hand_value():
    # 8절 4번: w0 0.8, 명령 0, d 0.055, τ 0.065
    p = rp.Predictor([(-1.0, 0.0, 0.0)], 0.055, 0.065, hold=10.0)
    (x, y, yaw, v, w), _ = p.predict((0, 0, 0, 0, 0.8), 0.0, 0.055)
    assert w == pytest.approx(0.3432496, abs=1e-6)
    assert yaw == pytest.approx(0.0296888, abs=1e-6)


def test_two_segments_match_the_plugin_test_value():
    # 플러그인 시험과 같은 입력: 0.035 s 뒤 명령이 바뀐다(Codex가 손으로 푼 값 0.0520610, 0.1593946, 0.3141394)
    p = rp.Predictor([(-0.055, 0.1, 0.5), (-0.02, 0.0, -0.3)], 0.055, 0.065, hold=10.0)
    (x, y, yaw, v, w), unk = p.predict((0, 0, 0.3, 0.05, 0.2), 0.0, 0.055)
    assert not unk
    assert (v, w, yaw) == pytest.approx((0.05206105, 0.15939458, 0.31413935), abs=1e-7)


def test_no_command_or_a_stale_command_holds_the_velocity():
    for cmds in ([], [(-1.0, 0.1, 0.5)]):
        p = rp.Predictor(cmds, 0.055, 0.065)
        (x, y, yaw, v, w), unk = p.predict((0, 0, 0, 0.1, 0.0), 0.0, 0.055)
        assert unk and v == 0.1 and x == pytest.approx(0.0055)


def test_a_command_going_stale_inside_the_horizon_splits_the_segment():
    p = rp.Predictor([(-0.235, 0.0, 0.0)], 0.055, 0.0)      # 0.02에서 낡는다
    (x, y, yaw, v, w), unk = p.predict((0, 0, 0, 0.1, 0.0), 0.0, 0.055)
    assert unk and v == 0.0 and x == pytest.approx(0.0)       # τ 0: 첫 조각에서 명령 0, 낡은 뒤에는 그 속도 유지


def test_stamp_age_is_clamped_and_bad_stamps_give_zero_age():
    p = rp.Predictor([], 0.055, 0.065)
    assert p.predict_at((0, 0, 0, 0, 0), 10.0, 9.97)[1] == pytest.approx(9.97)
    assert p.predict_at((0, 0, 0, 0, 0), 10.0, 9.0)[1] == pytest.approx(9.9)
    assert p.predict_at((0, 0, 0, 0, 0), 10.0, 0.0)[1] == 10.0
    assert p.predict_at((0, 0, 0, 0, 0), 10.0, 10.5)[1] == 10.0


def test_replay_on_a_perfect_first_order_robot_has_near_zero_error():
    # 명령 w = 0.5가 d 0.055 뒤 τ 0.065로 먹히는 로봇을 만들어 재생한다
    d, tau, dt = 0.055, 0.065, 0.001
    w, yaw, odom = 0.0, 0.0, []
    for i in range(3000):
        t = i * dt
        u = 0.5 if t - d >= 0.2 else 0.0
        w += (u - w) * (1 - math.exp(-dt / tau))
        yaw += w * dt
        if i % 36 == 0:
            odom.append((t + 0.004, t, 0.0, 0.0, yaw, 0.0, w))
    cmds = [(0.2 + k * 0.05, 0.0, 0.5) for k in range(60)]
    rows, dropped, unknown, n = rp.replay(odom, cmds, d, tau)
    s = rp.pe.summarize(rows, dropped)
    assert n > 50 and s["all"]["yaw_pred"]["p95"] < 0.002
    assert s["all"]["yaw_none"]["p50"] > 10 * s["all"]["yaw_pred"]["p50"]
