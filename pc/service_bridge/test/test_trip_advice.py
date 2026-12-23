"""보류 · 멈춤 운반 건의 제안(core/trip_advice.py): 고를 수 있는 명령, 제안 검사, 견줄 규칙 둘."""
import json
from pathlib import Path

import pytest

from service_bridge.core import trip_advice as ta

CASES = Path(__file__).parents[1] / "service_bridge" / "web" / "static" / "test" / "hold_buttons_cases.json"


def trip(status="FILLING_PAUSE", items=((1, 3, 1, 0),), **more):
    keys = ("product_id", "qty_ordered", "qty_placed", "qty_missing")
    return {"trip_id": "T1", "status": status, "items": [dict(zip(keys, i, strict=True)) for i in items], **more}


ROBOT_FAULT = {"status": "HELD", "hold_reason": "ROBOT_FAULT", "held_from": "FILLING", "revived": False}


@pytest.mark.parametrize("case", json.loads(CASES.read_text(encoding="utf-8")))
def test_holds_offer_the_same_buttons_as_the_screen(case):
    want = case["buttons"]
    if want is None:  # not a detached hold: tripButtons in admin/state.js
        want = {"HELD": ["force_partial"], "FILLING_PAUSE": ["resume_fill", "mark_missing"]}.get(case["status"], [])
    t = trip(items=((1, case["placed"] + 1, case["placed"], 0),),
             **{k: case[k] for k in ("status", "hold_reason", "held_from", "revived")})
    assert list(ta.options(t)) == want


@pytest.mark.parametrize("data, arm_unknown, want", [
    (trip("HELD", hold_reason="ARM_FAULT", held_from="FILLING", revived=False), False, ("force_partial",)),
    (trip("FILLING_PAUSE", pause_reason="OUT_OF_STOCK"), False, ("resume_fill", "mark_missing")),
    (trip("FILLING"), True, ("force_partial",)),
    (trip("FILLING"), False, ()),
    (trip("TRANSPORTING"), False, ()),
])
def test_options_of_trips_bound_to_a_robot(data, arm_unknown, want):
    assert ta.options(data, arm_unknown) == want


def test_nothing_left_to_mark_offers_only_resume():
    assert ta.options(trip(items=((1, 3, 1, 2),))) == ("resume_fill",)


def test_one_option_needs_no_model():
    held = trip("HELD", hold_reason="ARM_FAULT", held_from="FILLING", revived=False)
    assert ta.only_choice(held) == ta.Advice("force_partial", {}, source="rule")
    assert ta.only_choice(trip()) is None
    assert ta.only_choice(trip("TRANSPORTING")) is None


@pytest.mark.parametrize("advice, bad", [
    (ta.Advice("resume_fill"), ""),
    (ta.Advice("mark_missing", {1: 2}), ""),
    (ta.Advice("abort_trip"), "not an option"),
    (ta.Advice("force_partial"), "not an option"),
    (ta.Advice("mark_missing"), "no items"),
    (ta.Advice("mark_missing", {1: 3}), "remaining 2"),
    (ta.Advice("mark_missing", {9: 1}), "remaining 0"),
    (ta.Advice("mark_missing", {1: 0}), "bad count"),
    (ta.Advice("mark_missing", {1: True}), "bad count"),
    (ta.Advice("resume_fill", {1: 1}), "only mark_missing"),
])
def test_check_refuses_what_the_screen_would_not_send(advice, bad):
    got = ta.check(trip(), advice)
    assert (bad in got) if bad else got == ""


def test_advice_for_an_old_state_is_refused():
    before = trip()
    advice = ta.stamped(before, ta.Advice("resume_fill"))
    assert ta.check(before, advice) == ""
    assert "changed" in ta.check(trip(items=((1, 3, 2, 0),)), advice)
    assert "changed" in ta.check({**before, "pause_reason": "PICK_FAILED"}, advice)


def test_command_is_the_one_the_button_sends():
    assert ta.command(ta.Advice("mark_missing", {1: 2})) == ("resume_fill", {1: 2})
    assert ta.command(ta.Advice("force_ship")) == ("force_ship", {})


def test_first_button_rule():
    assert ta.rule_first(trip(**ROBOT_FAULT)).kind == "force_ship"
    assert ta.rule_first(trip()).kind == "resume_fill"
    assert ta.rule_first(trip("TRANSPORTING")) is None


@pytest.mark.parametrize("stock, kind, mark", [
    ({1: 5}, "resume_fill", {}),
    ({1: 2}, "resume_fill", {}),
    ({1: 1}, "mark_missing", {1: 1}),
    ({}, "mark_missing", {1: 2}),
])
def test_stock_rule_drops_only_what_the_shelf_lacks(stock, kind, mark):
    got = ta.rule_stock(trip(), stock)
    assert (got.kind, got.mark_missing) == (kind, mark)
    assert ta.check(trip(), got) == ""


def test_stock_rule_falls_back_to_the_first_button_on_a_robot_fault():
    assert ta.rule_stock(trip(**ROBOT_FAULT), {1: 0}).kind == "force_ship"
