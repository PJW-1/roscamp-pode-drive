"""analyze_gz 판정 · trial_gz 판 배치 시험(ROS 없이 도는 부분)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_gz as ag  # noqa: E402


def rec(goals, cmds, rtf=1.0, error="", obs_end=5.0, result_t=5.0):
    return {"error": error, "rtf": rtf, "obs_end": obs_end, "goals": goals,
            "cmd_nonzero": cmds, "b_moveto": {"accepted": True, "result_t": result_t,
                                              "success": True}}


def g(first, st, fb=None):
    return {"id": f"{first}", "known": False, "first": first, "st": st, "fb_first": fb,
            "fb_last": fb, "fb_n": 0 if fb is None else 1}


CLEAN = rec([g(0.02, [(0.02, 2), (5.0, 4)], 0.05)], [0.06, 0.1])
H1 = rec([g(0.01, [(0.01, 2), (0.02, 6)])], [], result_t=None, obs_end=30.0)
H2_BACK = rec([g(0.01, [(0.01, 1)]), g(1.05, [(1.05, 2), (5.0, 4)], 1.1)], [1.15])


def test_both_items_pass_when_v0_shows_them_and_v2_is_clean_or_recovers():
    v0, v2 = ag.tally([H1, rec([g(0.01, [(0.01, 1)])], [], result_t=None, obs_end=30.0)]), \
        ag.tally([CLEAN, H2_BACK])
    assert (v0["h1"], v0["h2"]) == (1, 1)
    assert (v2["h1"], v2["lost"], v2["lost_recovered"]) == (0, 1, 1)
    assert ag.verdict(v0, v2, n=2) == {"H1": "통과", "H2": "통과"}


def test_no_hazard_in_v0_means_no_verdict_and_v2_unmeasured_fails_first():
    assert ag.verdict(ag.tally([CLEAN]), ag.tally([CLEAN]), n=1) == {
        "H1": "판정 못 함(V0 재현 없음)", "H2": "판정 못 함(V0 재현 없음)"}
    bad = ag.tally([CLEAN, rec([], [], error="A did not start")])
    assert ag.verdict(ag.tally([H1, H1]), bad, n=2)["H1"] == "불합격(V2 못 잰 판)"


def test_v2_h1_or_unrecovered_h2_fails():
    v0 = ag.tally([H1, rec([g(0.01, [(0.01, 1)])], [], result_t=None, obs_end=30.0)])
    v2 = ag.tally([H1, rec([g(0.01, [(0.01, 1)])], [], result_t=None, obs_end=30.0)])
    assert ag.verdict(v0, v2, n=2) == {"H1": "불합격", "H2": "불합격"}


def test_low_rtf_trials_are_dropped_and_counted():
    t = ag.tally([CLEAN, rec([g(0.01, [(0.01, 2), (0.02, 6)])], [], rtf=0.85)])
    assert (t["trials"], t["low_rtf_dropped"], t["kept"], t["h1"]) == (2, 1, 1, 0)
    assert ag.verdict(ag.tally([]), t) == {"H1": "미실행", "H2": "미실행"}


def test_legs_alternate_and_each_b_end_is_the_next_start():
    tg = pytest.importorskip("trial_gz")
    for k in range(4):
        start, a, b = tg.leg(k)
        assert b == tg.leg(k + 1)[0]
        assert abs(a[0] - start[0]) > abs(b[0] - start[0]) > 0.5  # A가 B보다 멀다
        assert a[1] == b[1] == start[1] == tg.Y
    assert tg.leg(0)[0][2] == 0.0 and tg.leg(1)[0][2] == pytest.approx(math.pi)
    assert tg.rtf((0.0, 10.0), (2.0, 11.8)) == pytest.approx(0.9)
    assert tg.rtf(None, (1.0, 1.0)) is None


def test_a_short_run_gives_no_verdict():
    v0 = ag.tally([H1, rec([g(0.01, [(0.01, 1)])], [], result_t=None, obs_end=30.0)])
    v = ag.verdict(v0, ag.tally([CLEAN, H2_BACK]), n=100)
    assert v["H1"] == v["H2"] == "판정 못 함(판 수 부족: V0 2/100, V2 2/100)"


def test_a_trial_without_a_real_time_ratio_is_unmeasured_and_the_ratio_is_not_rounded_up():
    t = ag.tally([CLEAN, rec([g(0.02, [(0.02, 2), (5.0, 4)], 0.05)], [0.06], rtf=None),
                  rec([g(0.02, [(0.02, 2), (5.0, 4)], 0.05)], [0.06], rtf=0.8996)])
    assert (t["low_rtf_dropped"], t["kept"], t["unmeasured"]) == (1, 2, 1)
    assert "no real-time ratio" in t["unmeasured_reasons"]


def test_a_rejected_b_moveto_in_v2_fails_the_h2_item():
    v0 = ag.tally([H1, rec([g(0.01, [(0.01, 1)])], [], result_t=None, obs_end=30.0)])
    rejected = rec([g(0.5, [(0.5, 2), (5.0, 4)], 0.55)], [0.6], result_t=None)
    rejected["b_moveto"] = {"accepted": False}
    v2 = ag.tally([CLEAN, rejected])
    assert v2["rejected"] == 1
    assert ag.verdict(v0, v2, n=2) == {"H1": "통과", "H2": "불합격"}


def test_repeated_trial_numbers_give_no_verdict():
    a, b = dict(CLEAN, trial=0), dict(CLEAN, trial=0)
    v0 = ag.tally([dict(H1, trial=0), dict(H1, trial=0)])
    assert ag.tally([a, b])["repeated_trials"] == 1
    v = ag.verdict(v0, ag.tally([a, b]), n=2)
    assert v["H1"] == v["H2"] == "판정 못 함(판 번호 겹침: 앞 실행 기록이 섞임)"
