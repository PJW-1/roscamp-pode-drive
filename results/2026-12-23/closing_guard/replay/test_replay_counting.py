"""replay_closing.py 세기 규칙 시험(README 2.2절, Codex 지적 1 · 2 · 3 · 4).

실행: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_replay_counting.py
"""
import math

import numpy as np
import pytest

from closing_guard import caught_rays
from replay_closing import dodge_eval, fwd_intervals, person_reason, stop_eval


def ep(*ts):
    return dict(hits=[dict(t=t) for t in ts], t0=ts[0], t1=ts[-1] + 0.3)


def test_forward_intervals_end_at_the_next_command_or_after_fresh():
    cmd = [(0.0, 0.1, 0.0), (0.1, 0.1, 0.0), (0.2, 0.0, 0.0), (1.0, 0.1, 0.0), (3.0, 0.0, 0.0)]
    assert fwd_intervals(cmd) == [(0.0, 0.2), (1.0, 1.5)]


def test_stop_needs_a_hit_inside_a_forward_interval_and_counts_only_the_overlap():
    fwd = [(0.0, 1.0)]
    # 걸림은 1.2 s뿐: 덩이(1.2 ~ 1.5)는 전진 구간 밖이라 멈춤이 아니다
    assert not stop_eval(ep(1.2), fwd)["stop"]
    # 걸림 0.8 · 1.0 · 1.2(덩이 0.8 ~ 1.5): 멈춤, 멈춘 시간은 겹침 0.2 s, 정당함은 0.8 · 1.0 걸림으로만
    r = stop_eval(ep(0.8, 1.0, 1.2), fwd)
    assert r["stop"]
    assert r["stop_s"] == pytest.approx(0.2)
    assert [h["t"] for h in r["hits"]] == [0.8, 1.0]


def test_dodge_candidate_uses_only_hits_inside_the_long_standing_overlap():
    stands = [(0.0, 0.5), (1.0, 3.0)]
    r = dodge_eval(ep(0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2), stands)
    assert r["dodge"]
    assert r["overlap"] == pytest.approx(1.5)
    assert [h["t"] for h in r["hits"]] == [1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2]
    # 짧은 겹침(0.2 ~ 0.5)의 걸림만 있으면 후보가 아니다
    assert not dodge_eval(ep(0.2, 0.4), stands)["dodge"]


def test_caught_rays_keep_only_runs_of_min_rays():
    near = np.zeros(360, dtype=bool)
    near[[100, 150, 151, 152, 200]] = True
    assert caught_rays(near, 2).tolist() == [150, 151, 152]
    assert caught_rays(near, 4).size == 0


def test_person_is_compared_in_the_map_frame_with_the_pose_at_each_stamp():
    # 사람을 잴 때 로봇은 yaw 0에서 base (0.3, 0)에 보았고, 걸릴 때는 90도 돌아 base (0.3, 0)에 점이 있다:
    # 지도에서는 (0.3, 0)과 (0, 0.3)으로 0.42 m 떨어져 같은 것이 아니다(base 좌표끼리 견주면 0 m)
    det = [((0.0, 0.0, 0.0), 0.3, 0.0)]
    assert person_reason((0.0, 0.0, math.pi / 2), [0.3], [0.0], det) is None
    # 지도에서 같은 자리(base 좌표는 다름)면 맞는다
    assert person_reason((0.0, 0.0, math.pi / 2), [0.0], [-0.3], det) is not None
