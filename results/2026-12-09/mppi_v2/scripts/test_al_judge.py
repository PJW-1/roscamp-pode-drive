import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import al_judge as aj  # noqa: E402


def _s(**kw):
    s = {"legs": 5, "ok": 5, "unknown": 0, "contact": 0, "stalled": 0, "turn_mean": 3.0, "over_mean": 5.0,
         "handoff_n": 4, "passby_n": 5}
    s.update(kw)
    return s


def test_five_items_and_grades():
    it, why = aj.judge("v4s_wide", _s(), {"legs": 10, "turn_mean": 2.5})
    assert all(it.values()) and not why and aj.grade(it, why) == "통과"
    it, why = aj.judge("v4s_wide", _s(turn_mean=3.6), {"legs": 10, "turn_mean": 2.5})
    assert it["4"] is False and aj.grade(it, why) == "미달"
    it, why = aj.judge("v4s_wide", _s(stalled=1), {"legs": 10, "turn_mean": 2.5})
    assert it["3"] is False and aj.grade(it, why) == "미달"


def test_short_runs_or_missing_rpp_cannot_pass():
    it, why = aj.judge("v4s_wide", _s(legs=4, ok=4), {"legs": 10, "turn_mean": 2.5})
    assert aj.grade(it, why) == "판정 못 함"
    it, why = aj.judge("oo_oi", _s(), None)
    assert it["4"] is None and aj.grade(it, why) == "판정 못 함"


def test_passby_needs_four_of_five_on_the_two_cart_scene():
    it, why = aj.judge("v4s_two", _s(passby_n=3), {"legs": 10, "turn_mean": 2.5})
    assert aj.grade(it, why) == "판정 못 함" and "3/5 < 4" in why[0]
    it, why = aj.judge("v4s_two", _s(passby_n=4), {"legs": 10, "turn_mean": 2.5})
    assert aj.grade(it, why) == "통과"
