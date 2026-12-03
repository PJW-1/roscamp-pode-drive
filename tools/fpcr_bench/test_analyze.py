"""analyze.classify를 만든 기록으로 본다(기준 2.4 정의).  python3 -m pytest tools/fpcr_bench"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import classify  # noqa: E402


def rec(goals, cmds, obs_end=3.0, b=None):
    return {"error": "", "obs_end": obs_end, "goals": goals, "cmd_nonzero": cmds,
            "b_moveto": b or {"accepted": True, "accept_t": 0.005}}


def goal(first, st, fb=None, known=False, gid="b"):
    return {"id": gid, "known": known, "first": first, "st": st, "fb_first": fb}


A = goal(-0.3, [(-0.3, 2), (0.05, 6)], fb=-0.29, known=True, gid="a")


def test_normal_override_recovers():
    c = classify(rec([A, goal(0.01, [(0.01, 2)], fb=0.05)], [0.0, 0.05, 0.1]))
    assert not (c["h1"] or c["h2"] or c["unaccepted"]) and c["rec_s"] == 0.1


def test_h1_aborted_without_feedback_then_resend_recovers():
    b = goal(0.01, [(0.01, 2), (0.06, 6)])
    r = goal(0.2, [(0.2, 2)], fb=0.25, gid="r")
    c = classify(rec([A, b, r], [0.3]))
    assert c["h1"] and not c["h2"] and c["recovered"] and c["rec_s"] == 0.3


def test_h2_no_feedback_for_1s():
    c = classify(rec([A, goal(0.01, [(0.01, 1)])], []))
    assert c["h2"] and not c["h1"] and not c["recovered"]


def test_h2_then_resend_recovers_within_1_5s():
    b = goal(0.01, [(0.01, 1), (1.2, 6)])
    r = goal(1.2, [(1.2, 2)], fb=1.25, gid="r")
    c = classify(rec([A, b, r], [1.3]))
    # 밀려난 B goal은 피드백 없이 ABORTED라 글자 그대로 H1이기도 하다(따로 센다)
    assert c["h2"] and c["recovered"] and c["h1"] and c["h1_after_h2"]


def test_unaccepted():
    c = classify(rec([A], []))
    assert c["unaccepted"] and not c["h2"]


def test_cmd_before_feedback_does_not_count():
    c = classify(rec([A, goal(0.01, [(0.01, 2)], fb=1.6)], [0.02, 0.5]))
    assert not c["recovered"]


def test_events_after_3s_window_ignored():
    # g0는 B MoveTo 끝까지 기록하지만 판정은 3.0 s 안만
    b = goal(0.01, [(0.01, 2), (3.5, 6)])
    c = classify(rec([A, b], [], obs_end=6.0))
    assert not c["h1"] and c["h2"]


def test_moveto_ended_early_keeps_h1():
    b = goal(0.01, [(0.01, 2), (0.05, 6)])
    c = classify(rec([A, b], [], obs_end=0.2,
                     b={"accepted": True, "result_t": 0.2, "success": False,
                        "reason": "NAV_ABORTED"}))
    assert c["h1"] and not c["unmeasured"]


def test_mean_track_keeps_the_tail_of_longer_tracks():
    from analyze import mean_track
    short = [(0.0, 0.0, 0.0), (1.0, 0.05, 0.0)]
    long = [(0.0, 0.0, 0.0), (1.0, 0.10, 0.0), (2.0, 0.10, 0.10)]
    m = mean_track([short, long])
    assert len(m) == len(mean_track([long])) > len(mean_track([short]))  # 긴 궤적 끝까지
    assert m[-1][0] == pytest.approx(0.075)  # 짧은 궤적은 끝점(0.05, 0)에 머문다
    assert m[-1][1] > 0.04


def test_mean_track_ends_at_the_real_last_point():
    from analyze import mean_track
    m = mean_track([[(0.0, 0.0, 0.0), (1.0, 0.019, 0.0)]])
    assert m[-1] == pytest.approx((0.019, 0.0))
