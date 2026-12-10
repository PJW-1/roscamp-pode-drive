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


# ---- 3.2절 (지연 보상) ----

T_L1 = {"to_e3": [15.0, 16.0, 15.5, 16.5, 15.2] * 2, "to_oout": [14.0, 14.5, 13.8, 14.2, 14.4] * 2}


def _t(shift_e3=0.0, shift_oout=0.0):
    return {"to_e3": [t + shift_e3 for t in T_L1["to_e3"]], "to_oout": [t + shift_oout for t in T_L1["to_oout"]]}


def _g32(Sc=None, Sl=None, Tc=None, safe=None):
    return b6.grade_32(Sc or _s(LOW), Sl or _s(HIGH), Tc or _t(), T_L1,
                       safe or [(_safe(), _safe()), (_safe(), _safe())])


def test_32_passes_when_safe_not_slower_and_reintervention_is_half_or_less():
    v = _g32()
    assert v["grade"] == "통과" and v["c1"] and v["c2"] and v["c3"]


def test_32_reintervention_must_be_half_of_l1_or_less():
    half = [x / 2 for x in HIGH]
    assert _g32(Sc=_s(half))["c3"] is True
    over = [x / 2 + 0.01 for x in HIGH]
    v = _g32(Sc=_s(over))
    assert v["c3"] is False and v["grade"] == "미달" and v["failed"] == ["3"]


def test_32_time_is_checked_in_each_direction_against_two_se():
    v = _g32(Tc=_t(shift_oout=5.0))
    assert v["c2"] is False and v["grade"] == "미달" and v["failed"] == ["2"]
    assert abs(v["time"]["to_oout"][0] - 5.0) < 1e-9
    assert _g32(Tc=_t(shift_e3=-3.0, shift_oout=0.05))["c2"] is True


def test_32_safety_needs_both_cells():
    for bad in (_safe(ok=19), _safe(stalled=1), _safe(contact=1), _safe(complete=False)):
        v = _g32(safe=[(_safe(), _safe()), (bad, _safe())])
        assert v["c1"] is False and v["grade"] == "미달" and "1" in v["failed"]
    assert _g32(safe=[(_safe(contact=1), _safe(contact=1)), (_safe(), _safe())])["grade"] == "통과"


def test_32_gives_no_verdict_without_the_box_cell_or_with_unknown_values():
    assert _g32(safe=[(_safe(), _safe()), None])["grade"] == "판정 못 함(e3_box 칸 없음)"
    assert _g32(safe=[(_safe(unknown=1), _safe()), (_safe(), _safe())])["grade"] == "판정 못 함(값을 모르는 구간 있음)"
    assert _g32(safe=[(_safe(), _safe(complete=False)), (_safe(), _safe())])["grade"] == "판정 못 함(L1 구간 모자람)"
    v = _g32(Tc={"to_e3": [15.0], "to_oout": T_L1["to_oout"]})
    assert v["grade"] == "판정 못 함(시간을 견줄 구간 모자람)"


def test_32_a_failed_item_wins_over_a_missing_box_cell():
    v = _g32(Sc=_s(HIGH), safe=[(_safe(), _safe()), None])
    assert v["grade"] == "미달" and v["failed"] == ["3"]


def test_32_time_fails_in_either_direction():
    v = _g32(Tc=_t(shift_e3=5.0))
    assert v["c2"] is False and v["failed"] == ["2"]


def test_32_safety_fails_in_the_oe3_cell_too():
    for bad in (_safe(ok=19), _safe(stalled=1), _safe(contact=1), _safe(complete=False)):
        v = _g32(safe=[(bad, _safe()), (_safe(), _safe())])
        assert v["c1"] is False and v["grade"] == "미달" and "1" in v["failed"]


def test_32_a_seen_failure_is_shown_even_when_other_values_are_unknown():
    v = _g32(safe=[(_safe(stalled=1, unknown=1), _safe()), (_safe(), _safe())])
    assert v["grade"] == "미달" and v["failed"] == ["1"]
    v = _g32(Tc={"to_e3": [15.0], "to_oout": T_L1["to_oout"]}, safe=[(_safe(ok=11), _safe()), (_safe(), _safe())])
    assert v["grade"] == "미달" and v["failed"] == ["1"]
    # L1의 접촉 수를 믿을 수 없으면 접촉 비교로는 못 채움을 확정하지 않는다
    v = _g32(safe=[(_safe(contact=1), _safe(unknown=1)), (_safe(), _safe())])
    assert v["grade"] == "판정 못 함(값을 모르는 구간 있음)" and v["c1"] is None


def test_32_has_no_tolerance_on_the_reintervention_bar():
    over = [x / 2 for x in HIGH[:-1]] + [HIGH[-1] / 2 + 1e-8]
    v = _g32(Sc=_s(over))
    assert v["c3"] is False and v["failed"] == ["3"]


def test_32_gives_no_verdict_with_more_than_ten_repeats():
    extra = dict(_safe(), extra=True)
    assert _g32(safe=[(_safe(), extra), (_safe(), _safe())])["grade"] == "판정 못 함(구간이 10판보다 많음)"
    assert _g32(safe=[(extra, _safe()), (_safe(), _safe())])["grade"] == "판정 못 함(구간이 10판보다 많음)"


def test_safety_marks_more_than_ten_repeats():
    legs = [{"leg": d, "ok": True, "blocked": 0, "stall_far_s": 0.0, "repeat": r, "body_min_m": 0.05,
             "mid_reint_cmd_s": 1.0} for d in ("to_e3", "to_oout") for r in range(11)]
    assert b6.safety(legs, "oe3")["extra"] is True
    assert b6.safety(legs[:20], "oe3")["extra"] is False


def test_32_pairs_take_the_box_cell_only_when_it_is_the_e3_box_scene():
    m = {"scen": "oe3", "safe": {"C": _safe(), b6.L1: _safe()}}
    box = {"scen": "e3_box", "safe": {"C": _safe(), b6.L1: _safe()}}
    assert b6.safe_pairs32(m, {"B": box}, "B", "C")[1] == (_safe(), _safe())
    assert b6.safe_pairs32(m, {"B": m}, "B", "C")[1] is None      # 같은 oe3 칸을 두 번 주면 없는 것으로
    assert b6.safe_pairs32(m, {}, "", "C")[1] is None
    import pytest
    with pytest.raises(ValueError):
        b6.safe_pairs32(box, {"B": box}, "B", "C")               # 첫 칸은 oe3여야 한다


# ---- 5.4절 (민감도) ----

def test_sens_grades_one_cell_without_the_box_cell():
    m = {"scen": "oe3", "safe": {"C": _safe(), b6.L1: _safe()}, "S": {"C": _s(LOW), b6.L1: _s(HIGH)},
         "times": {"C": _t(), b6.L1: T_L1}}
    assert b6.grade_sens(m, "C")["grade"] == "견딤"
    m["S"]["C"] = _s(HIGH)
    v = b6.grade_sens(m, "C")
    assert v["grade"] == "못 견딤" and v["failed"] == ["3"]
    m["S"]["C"] = _s(LOW)
    m["safe"]["C"] = _safe(stalled=1)
    assert b6.grade_sens(m, "C")["failed"] == ["1"]
    m["safe"]["C"] = _safe(unknown=1)
    assert b6.grade_sens(m, "C")["grade"].startswith("판정 못 함")
    import pytest
    with pytest.raises(ValueError):
        b6.grade_sens(dict(m, scen="e3_box"), "C")


def _sens_cell(names):
    return {"scen": "oe3", "safe": {n: _safe() for n in names}, "S": {n: _s(LOW) for n in names},
            "times": {n: _t() for n in names}}


def test_sens_rows_cover_every_variant_named_for_the_cell_and_do_not_grade_the_base_g():
    G = "FollowPathMPPI_G"
    names = [b6.L1, G, G + "_d044", G + "_d066"]
    m = _sens_cell([b6.L1, G, G + "_d044"])          # d066은 자료가 없다
    m["S"][b6.L1] = _s(HIGH)
    m["times"][b6.L1] = T_L1
    rows = b6.sens_rows(m, names)
    assert list(rows) == [G, G + "_d044", G + "_d066"]
    assert rows[G]["grade"] == "기준(판정 안 함)" and rows[G]["c3"] is True
    assert rows[G + "_d044"]["grade"] == "견딤" and "vs_g" in rows[G + "_d044"]
    assert rows[G + "_d066"]["grade"] == "판정 못 함(자료 없음)"
    del m["S"][b6.L1]
    assert all(v["grade"] == "판정 못 함(L1 자료 없음)" for v in b6.sens_rows(m, names).values())


def test_cell_controllers_are_read_from_cell_txt(tmp_path):
    (tmp_path / "cell.txt").write_text("cell S_oe3 domain 65 config /x/oe3.yaml scenario oe3 controllers A B_c D repeats 10\n"
                                       "cmd_response x\n", encoding="utf-8")
    assert b6.cell_controllers(tmp_path) == ["A", "B_c", "D"]
