"""rot_judge.py 합성 데이터 시험: 값을 아는 다리를 만들어 판정이 맞는지 본다."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rot_judge as rj  # noqa: E402

D = math.radians


def lerp(t, pts):
    """(시각, 값) 꺾은선 보간."""
    for (ta, va), (tb, vb) in zip(pts, pts[1:]):
        if ta <= t <= tb:
            return va + (vb - va) * (t - ta) / (tb - ta)
    return pts[-1][1] if t > pts[-1][0] else pts[0][1]


# 고개(도): 90 → 회전 → 넘김 때 11 → -20(넘침 20) → +8 → -6 → 0
YAW = [(0, 90), (1, 90), (2, 11), (2.5, -20), (4, 8), (5.5, -6), (7, 0), (30, 0)]
X = [(0, 0), (2, 0), (22, 2.0), (30, 2.0)]


def synth():
    d = {'cmd': [], 'odom': [], 'pose': [], 'plans': []}
    path = [(i * 0.05, 0.0) for i in range(41)]
    d['plans'].append((0.5, path))
    for k in range(300):
        t = k * 0.1
        if t < 1.0:
            v, w = 0.0, 0.0
        elif t < 2.0 - 1e-9:
            v, w = 0.0, -1.0                       # 회전 단계
        elif 12.0 - 1e-9 <= t < 12.5 - 1e-9:
            v, w = 0.0, 0.5                        # 되넘김 0.5 s
        elif 14.0 - 1e-9 <= t < 14.2 - 1e-9:
            v, w = 0.0, 0.5                        # 0.2 s: 안 셈
        elif 21.0 - 1e-9 <= t < 22.0 - 1e-9:
            v, w = 0.0, 0.3                        # 목표 0.15 m 안: 안 셈
        elif t < 22.0:
            v, w = 0.1, 0.0
        else:
            v, w = 0.0, 0.0
        d['cmd'].append((t, v, w))
    for k in range(900):
        t = k / 30
        if t < 1.0 or t >= 22.0 or 10.0 <= t < 10.8:
            v, w = 0.0, 0.0                        # 10.0~10.8: 멈칫 0.8 s
        elif t < 2.0:
            v, w = 0.0, -1.0
        else:
            v, w = 0.1, 0.0
        d['odom'].append((t, v, w))
        d['pose'].append((t, lerp(t, X), 0.0, rj.wrap(D(lerp(t, YAW)))))
    return d


def test_turn_leg_known_values():
    r = rj.judge(rj.Leg(synth(), 'syn', 'turn', 0.0, 30.0))
    assert r['rot'] == '있음'
    assert r['rot_start'] == pytest.approx(1.0)
    assert r['handover'] == pytest.approx(2.0)
    assert r['rot_dir'] == '-'
    assert r['yaw_h_deg'] == pytest.approx(11.0, abs=0.5)
    assert r['psi_h_deg'] == pytest.approx(0.0, abs=1e-6)
    assert r['over_deg'] == pytest.approx(20.0, abs=0.5)
    assert r['over_at'] == pytest.approx(2.5, abs=0.05)
    assert r['wob_n'] == 2
    assert r['wob_max_deg'] == pytest.approx(20.0, abs=0.5)
    assert r['hes_n'] == 1
    assert r['hes_max_s'] == pytest.approx(0.8, abs=0.05)
    assert r['stop10_n'] == 0
    assert r['rerot_n'] == 1
    assert r['dur_s'] == pytest.approx(30.0)


def test_no_rotation():
    d = synth()
    d['cmd'] = [(t, 0.1 if t >= 1.0 else 0.0, -1.0 if t >= 1.0 else 0.0) for t, _, _ in d['cmd']]
    r = rj.judge(rj.Leg(d, 'syn', 'turn', 0.0, 30.0))
    assert r['rot'] == '회전 없음'
    assert r['over_deg'] == ''


def test_stop10():
    d = synth()
    d['odom'] = [(t, 0.0, 0.0) if 3.0 <= t < 14.0 else (t, v, w) for t, v, w in d['odom']]
    r = rj.judge(rj.Leg(d, 'syn', 'turn', 0.0, 30.0))
    assert r['stop10_n'] == 1
    assert r['hes_max_s'] == pytest.approx(11.0, abs=0.05)


def test_psi_lookahead_and_end():
    path = [(0, 0), (0.1, 0), (0.1, 0.1), (0.1, 0.2)]
    # 가장 가까운 점 (0,0)에서 0.15 m 앞 = (0.1, 0.05)
    assert rj.psi_of(path, 0.0, 0.0) == pytest.approx(math.atan2(0.05, 0.1))
    # 끝 점이 가장 가까우면 마지막 마디 방향
    assert rj.psi_of(path, 0.1, 0.3) == pytest.approx(math.pi / 2)


def test_extrema_drops_window_edges():
    assert rj.extrema([10, 0, -10, -8, 5, 3]) == [-10, 5]


def test_o_exit():
    d = {'cmd': [], 'plans': [], 'odom': [(0.0, 0.0, 0.0), (0.1, 0.1, 0.0)],
         'pose': [(0.0, 0.30, 0.89, math.pi), (0.5, 0.19, 0.78, -math.pi / 2),
                  (1.0, 0.10, 0.70, -math.pi / 2), (1.5, 0.215, 0.75, -math.pi / 2),
                  (2.0, 0.20, 0.64, -math.pi / 2)]}
    r = rj.judge(rj.Leg(d, 'o', 'o_exit', 0.0, 2.0, (0.2, 0.64)))
    assert r['rot'] == '해당 없음'
    assert r['gap_cm'] == pytest.approx(4.4, abs=1e-6)
    assert r['gap_x'] == pytest.approx(0.10)
    assert r['line_west_cm'] == pytest.approx(10.0)
    assert r['line_east_cm'] == pytest.approx(1.5)
    assert r['line_wob'] == 'yes'
    assert 'handover' not in r
