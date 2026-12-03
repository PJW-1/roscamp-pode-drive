"""b6_analyze.py의 3.1절 판정 시험(bag · Gazebo 없이)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import b6_analyze as b6  # noqa: E402


def _h(n, over):
    return {"n": n, "ratio": {"overshoot": over}}


def _s(reint):
    return {"reint": reint, "reint_mean": sum(reint) / len(reint)}


def _safe(ok=20, contact=0, stalled=0, complete=True, unknown=0):
    return {"legs": 20, "ok": ok, "complete": complete, "contact_reps": contact, "stalled": stalled,
            "unknown": unknown}


LOW, HIGH = [2.0, 2.2, 1.8, 2.1] * 5, [6.0, 6.5, 5.5, 6.2] * 5


def test_support_needs_both_the_overshoot_drop_and_the_reintervention_drop():
    v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH), [(_safe(), _safe())])
    assert v["grade"] == "지지" and v["c1"] and v["c2"] and v["c3"]
    v = b6.grade_31(_h(60, 0.60), _h(100, 0.68), _s(LOW), _s(HIGH), [(_safe(), _safe())])
    assert v["grade"] == "약함" and not v["c1"] and v["c2"]
    v = b6.grade_31(_h(60, 0.60), _h(100, 0.68), _s(HIGH), _s(HIGH), [(_safe(), _safe())])
    assert v["grade"] == "배제"


def test_the_overshoot_drop_counts_at_exactly_ten_points():
    v = b6.grade_31(_h(50, 0.58), _h(100, 0.68), _s(HIGH), _s(HIGH), [(_safe(), _safe())])
    assert v["c1"] is True and v["grade"] == "약함"


def test_a_failed_safety_item_overrides_the_grade():
    for bad in (_safe(ok=19), _safe(stalled=1), _safe(contact=1), _safe(complete=False)):
        v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH), [(bad, _safe())])
        assert v["grade"] == "③ 못 채움" and v["grade_12"] == "지지"
    # e3_box 칸에서만 접촉이 늘어도 ③을 못 채운다. L1과 같은 수면 채운다
    v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH),
                    [(_safe(), _safe()), (_safe(contact=2), _safe(contact=1))])
    assert v["grade"] == "③ 못 채움"
    v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH),
                    [(_safe(), _safe()), (_safe(contact=1), _safe(contact=1))])
    assert v["grade"] == "지지"


def test_fewer_than_twenty_handoffs_gives_no_verdict():
    v = b6.grade_31(_h(19, 0.10), _h(100, 0.68), _s(LOW), _s(HIGH), [(_safe(), _safe())])
    assert v["grade"] == "판정 못 함"


def test_stalled_counts_blocked_legs_and_far_stalls_over_ten_seconds():
    legs = [{"blocked": 0, "stall_far_s": 9.9}, {"blocked": 1, "stall_far_s": None}, {"blocked": 0, "stall_far_s": 10.5}]
    assert b6.stalled(legs) == 2


def test_safety_needs_ten_repeats_of_every_leg_of_the_scene():
    legs = [{"leg": d, "ok": True, "blocked": 0, "stall_far_s": None, "repeat": r, "body_min_m": 0.05,
             "mid_reint_cmd_s": 1.0} for d in ("to_e3", "to_oout") for r in range(10)]
    s = b6.safety(legs, "oe3")
    assert s["complete"] and s["ok"] == 20 and s["stalled"] == 0
    assert b6.safety(legs[:19], "oe3")["complete"] is False


def test_a_missing_e3_box_cell_leaves_the_safety_item_unjudged():
    # 3.1절 ③은 두 칸 모두에서 본다. e3_box 칸이 없거나 그 칸에 후보가 없으면 ③을 채운 것으로 치지 않는다
    v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH), [(_safe(), _safe()), None])
    assert v["c3"] is None and v["grade"] == "③ 판정 못 함(e3_box 칸 없음)" and v["grade_12"] == "지지"
    # 있는 칸에서 이미 못 채웠으면 못 채움이다
    v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH), [(_safe(stalled=1), _safe()), None])
    assert v["grade"] == "③ 못 채움"


def test_an_incomplete_or_unknown_l1_or_candidate_gives_no_verdict():
    for pair in ((_safe(), _safe(complete=False)), (_safe(), _safe(unknown=1)), (_safe(unknown=2), _safe())):
        v = b6.grade_31(_h(60, 0.40), _h(100, 0.68), _s(LOW), _s(HIGH), [pair, (_safe(), _safe())])
        assert v["grade"].startswith("판정 못 함"), pair
        assert v["c3"] is None, pair   # 판정하지 않은 줄의 ③을 "채움"으로 보이지 않는다


def test_safety_counts_legs_whose_contact_or_reintervention_is_unknown():
    legs = [{"leg": d, "ok": True, "blocked": 0, "stall_far_s": 0.0, "repeat": r, "body_min_m": 0.05,
             "mid_reint_cmd_s": 1.0} for d in ("to_e3", "to_oout") for r in range(10)]
    assert b6.safety(legs, "oe3")["unknown"] == 0
    legs[0]["body_min_m"] = None
    legs[1]["mid_reint_cmd_s"] = None
    assert b6.safety(legs, "oe3")["unknown"] == 2


def test_safe_pairs_treat_a_named_but_absent_box_cell_as_missing():
    m = {"safe": {"C": _safe(), b6.L1: _safe()}}
    assert b6.safe_pairs(m, {}, "N_e3box", "C") == [(_safe(), _safe()), None]
    assert b6.safe_pairs(m, {"N_e3box": {"safe": {b6.L1: _safe()}}}, "N_e3box", "C")[1] is None
    assert b6.safe_pairs(m, {"N_e3box": m}, "N_e3box", "C")[1] == (_safe(), _safe())
    assert b6.safe_pairs(m, {}, "", "C")[1] is None
