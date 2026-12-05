"""청소 로봇 비키기 v2(12-06).

시간으로 본 만남, 지난 점으로 이어 하기, 줄 나누기, 서 있는 로봇은 정적 장애물.

네 가지 모두 파라미터로 켜고 기본은 끔이다(끄면 12-05 동작과 같다).
- clean_meet_eta_s: 운반 로봇이 겹치는 곳에 이 시간 안에 닿을 때만 만남·겹침으로 본다(0이면 끔)
- clean_resume_pass_m: 비켜 준 운반 로봇이 만남 점을 지나 이만큼 멀어지면
  그 로봇의 base를 지금 자리부터만 본다(0이면 끔)
- clean_split_line: 서 있는 운반 로봇 둘레의 줄 조각만 건너뛰고 앞뒤는 청소한다
- clean_parked_static: 서 있는 운반 로봇은 몸 + 여유만 보고 base · 띠 · 쥔 지점은 보지 않는다
"""
from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.zone.cleaning import LINE, LINES
from fleet_core.traffic.zone.controller import ZoneTraffic
from fleet_core.traffic.zone.robots import Goal, MoveOrder
from fleet_core.traffic.zone.routes import NAV_GOAL, Route, eta_speed
from test_zone_cleaning import CLEANER_NAME, World

NEW = {"clean_meet_eta_s": 0.0, "clean_resume_pass_m": 0.0, "clean_split_line": False,
       "clean_parked_static": False}
AISLE_Y = 0.638  # 가운데 통로(줄 5 · 6)
# E-2(0.38, 0.24) 바로 위를 지나는 줄: 지도 지점은 E-2 하나만 든다(test_zone_clean_conflict와 같다)
LINE_PTS = [(0.30, 0.30), (0.46, 0.30)]


def _traffic(cleaner=(0.12, 0.10), other=(1.66, 0.15), **changes):
    site = load_fleet_map("v7")
    params = replace(load_params(), **changes)
    t = ZoneTraffic(site, params, ["pode1", CLEANER_NAME], lambda: 0.0, cleaners=(CLEANER_NAME,))
    for name, (x, y) in (("pode1", other), (CLEANER_NAME, cleaner)):
        t.on_robot_state(name, x, y, 0.0, "IDLE")
    t.tick()
    # 나가기 다리는 거두고 선 청소 로봇으로 본다(만남 판단이 '서 있음'을 본다)
    job = t._cleaners[CLEANER_NAME]
    job.goal_id, job.leg = None, None
    return t, t._robots[CLEANER_NAME], t._robots["pode1"]


def _drive(other, *polyline, waiting=False):
    """운반 로봇에게 꺾은선 하나짜리 route와 goal을 준다(waiting이면 base 끝에서 기다리는 중)."""
    other.route = Route("X", [SimpleNamespace(points=tuple(polyline))], done=0, granted=1)
    other.goal = Goal("move", 900, 1, "X", NAV_GOAL)
    other.move_order = MoveOrder("o1", [], waiting=waiting)


def _place(t, name, xy):
    m = t._robots[name]
    m.x, m.y = xy


# ---- 기본은 모두 끔 ----
def test_the_new_yield_rules_are_off_by_default():
    p = load_params()
    assert {k: getattr(p, k) for k in NEW} == NEW


# ---- 1. 시간으로 본 만남(clean_meet_eta_s) ----
def _standing_in_the_aisle(**changes):
    """청소 로봇이 가운데 통로(1.0, AISLE_Y)에 서 있고, pode1이 동쪽 gap m 밖에서 서쪽으로 온다."""
    t, c, o = _traffic(cleaner=(1.0, AISLE_Y), other=(1.9, AISLE_Y), **changes)
    _place(t, "pode1", (1.6, AISLE_Y))
    _drive(o, (1.6, AISLE_Y), (0.7, AISLE_Y))
    return t, c, o


def _eta_to_meet(t):
    """pode1이 청소 로봇에서 띠 반폭 + 몸 반지름 안에 처음 드는 곳까지의 시간."""
    p = t.params
    reach = p.clean_yield_band_m / 2 + p.footprint_radius_m
    return (1.6 - 1.0 - reach) / eta_speed(p, NAV_GOAL)


def test_off_a_far_transport_on_the_way_is_a_meeting():
    t, c, _ = _standing_in_the_aisle()
    other, why = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is not None and "stands in pode1's way" in why


def test_on_a_transport_further_than_the_eta_is_not_a_meeting_yet():
    t, c, _ = _standing_in_the_aisle(clean_meet_eta_s=1.0)
    assert _eta_to_meet(t) > 1.5
    other, _ = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is None


def test_on_a_transport_within_the_eta_is_a_meeting():
    t, c, _ = _standing_in_the_aisle(clean_meet_eta_s=1.0)
    t2, c2, _ = _standing_in_the_aisle(clean_meet_eta_s=_eta_to_meet(t) + 0.5)
    other, why = t2._clean_meeting(c2, t2._cleaners[CLEANER_NAME])
    assert other is not None and "stands in pode1's way" in why


def test_on_once_yielding_the_eta_does_not_end_the_meeting():
    """비키기를 시작한 뒤에는 ETA로 만남을 끊지 않는다(10 s · 30 s 집 가기 시계가 옛 뜻 그대로)."""
    t, c, _ = _standing_in_the_aisle(clean_meet_eta_s=1.0)
    t._cleaners[CLEANER_NAME].yield_for = "pode1"
    other, _ = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is not None and other.name == "pode1"


def test_on_a_far_base_does_not_hold_back_a_line_and_a_near_one_does():
    leg_pts = [(0.9, AISLE_Y), (1.2, AISLE_Y)]
    t, c, o = _standing_in_the_aisle()
    leg = t._leg(LINE, "clean_line_5", leg_pts, None, 5)
    assert "pode1's base passes near" in t._clean_conflict(c, leg)
    far = (1.6 - 1.2 - t.params.clean_conflict_reach_m) / eta_speed(t.params, NAV_GOAL)
    t, c, o = _standing_in_the_aisle(clean_meet_eta_s=far - 0.5)
    assert t._clean_conflict(c, t._leg(LINE, "clean_line_5", leg_pts, None, 5)) == ""
    t, c, o = _standing_in_the_aisle(clean_meet_eta_s=far + 0.5)
    assert "pode1's base passes near" in t._clean_conflict(
        c, t._leg(LINE, "clean_line_5", leg_pts, None, 5))


def test_on_a_transport_waiting_for_a_node_the_cleaner_holds_meets_at_any_eta():
    t, c, o = _standing_in_the_aisle(clean_meet_eta_s=0.5)
    assert t.grants.force(CLEANER_NAME, [], ["GAP_S"])
    t.grants.note_waiting("pode1", ("GAP_S",))
    other, why = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is not None and "waits for ['GAP_S']" in why


@pytest.mark.parametrize("bad", [-1.0, math.inf])
def test_a_bad_meet_eta_is_refused(tmp_path, bad):
    import yaml
    from fleet_core.common.params import DEFAULT_PARAMS
    from fleet_core.common.params import load_params as load
    data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
    path = tmp_path / "p.yaml"
    path.write_text(yaml.safe_dump({**data, "clean_meet_eta_s": bad}), encoding="utf-8")
    with pytest.raises(ValueError, match="clean_meet_eta_s"):
        load(path)


# ---- 2. 지난 점으로 이어 하기(clean_resume_pass_m) ----
def _passed_east(at_x, **changes):
    """pode1이 서쪽에서 와서 만남 점(1.0, AISLE_Y)을 지나 at_x에 있다.
    지금 구간(base)은 0.6~1.8 전체다."""
    t, c, o = _traffic(cleaner=(1.0, 0.75), other=(1.9, AISLE_Y), **changes)
    _place(t, "pode1", (at_x, AISLE_Y))
    _drive(o, (0.6, AISLE_Y), (1.8, AISLE_Y))
    t._cleaners[CLEANER_NAME].meet = ("pode1", (1.0, AISLE_Y))
    leg = t._leg(LINE, "clean_line_8", [(1.0, AISLE_Y), (0.7, AISLE_Y)], None, 8)
    return t, c, leg


def test_off_the_base_behind_a_passed_transport_still_holds_the_line():
    t, c, leg = _passed_east(1.45)
    assert "pode1's base passes near" in t._clean_conflict(c, leg)


def test_on_once_past_the_meeting_point_by_the_margin_the_line_goes():
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    assert t._clean_conflict(c, leg) == ""


def test_on_before_the_margin_the_line_still_waits():
    t, c, leg = _passed_east(1.20, clean_resume_pass_m=0.30)
    assert "pode1's base passes near" in t._clean_conflict(c, leg)


def test_on_only_the_robot_yielded_to_is_seen_from_where_it_is():
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    t._cleaners[CLEANER_NAME].meet = ("pode2", (1.0, AISLE_Y))
    assert "pode1's base passes near" in t._clean_conflict(c, leg)


def test_on_a_way_that_comes_back_to_the_point_is_not_passed():
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    o = t._robots["pode1"]
    _drive(o, (0.6, AISLE_Y), (1.8, AISLE_Y), (1.8, 0.55), (0.9, 0.55))
    assert t._clean_conflict(c, leg) != ""


def test_yielding_keeps_the_meeting_point_only_when_on():
    for margin, kept in ((0.0, False), (0.30, True)):
        w = World({"pode1": "P-2", CLEANER_NAME: "P-1"},
                  params=replace(load_params(), clean_resume_pass_m=margin))
        k, a, b, line = w.to_line()
        w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
        w.pos["pode1"] = w.at(a, b, 0.5)
        w.step()
        t = w.t
        assert t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
        meet = w.job.meet
        if not kept:
            assert meet is None
        else:
            assert meet[0] == "pode1" and math.dist(meet[1], w.pos["pode1"]) < 1e-6


# ---- 3. 줄 나누기(clean_split_line)와 4. 서 있는 로봇은 정적 장애물(clean_parked_static) ----
def _line_beside_p3(k, **changes):
    """pode1이 P-3에 서 있고(goal 없음), 청소 로봇은 줄 k의 시작점에서 그 줄을 다음으로 보낸다."""
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=replace(load_params(), **changes))
    t, job = w.t, w.job
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.finish(out.goal_id)
    w.step()  # 나가기를 끝내고 첫 줄을 보낸다. 그 줄은 거두고 줄 k를 맨 앞에 둔다
    assert job.stage == LINES
    t._clean_cancel(t._robots[CLEANER_NAME], job)
    job.leg = None
    job.queue = [k] + [i for i in range(len(job.segs)) if i != k]
    w.pos[CLEANER_NAME] = job.segs[k][0]
    w.step()
    return w


def test_off_a_robot_standing_at_p3_holds_back_the_whole_lower_line():
    w = _line_beside_p3(12)
    assert w.events("CLEAN_LINE_WAIT")
    assert w.job.leg is None or w.job.leg.kind != LINE


def test_on_the_line_is_cleaned_up_to_the_robot_and_only_that_piece_is_left():
    w = _line_beside_p3(12, clean_split_line=True)
    p3, reach = w.site.node_pose("P-3"), w.params.clean_conflict_reach_m
    a, b = w.t._clean_plan.lines[12]
    assert w.job.leg is not None and w.job.leg.kind == LINE and w.job.leg.line == 12
    end = w.job.segs[12][1]
    assert w.job.segs[12][0] == a and reach < math.dist(end, p3) < reach + 0.01
    split = w.events("CLEAN_LINE_SPLIT")
    assert len(split) == 1 and "pode1" in split[0].detail and "cells" in split[0].detail
    # 뒤 조각은 없다(로봇이 줄 끝 옆): 건너뛴 조각은 자른 점부터 줄 끝까지
    assert w.job.splits == [(end, b)]
    assert len(w.job.segs) == len(w.t._clean_plan.lines)


def test_on_a_line_starting_beside_the_robot_starts_past_it():
    w = _line_beside_p3(13, clean_split_line=True)
    p3, reach = w.site.node_pose("P-3"), w.params.clean_conflict_reach_m
    a, b = w.t._clean_plan.lines[13]
    start = w.job.segs[13][0]
    assert w.job.segs[13][1] == b and reach < math.dist(start, p3) < reach + 0.01
    assert w.job.splits == [(a, start)]


def test_on_a_robot_in_the_middle_leaves_both_ends_to_clean():
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    a, b = job.segs[12]
    mid = w.at(a, b, 0.3)
    _place(t, "pode1", (mid[0], mid[1] - 0.05))
    job.queue = [12, 0]
    t._clean_split(t._robots[CLEANER_NAME], job, 12)
    n = len(t._clean_plan.lines)
    assert job.queue == [12, n, 0]
    assert job.segs[12][0] == a and job.segs[n][1] == b
    reach = w.params.clean_conflict_reach_m
    for q in (job.segs[12][1], job.segs[n][0]):
        assert reach < math.dist(q, (mid[0], mid[1] - 0.05)) < reach + 0.01
    assert job.splits == [(job.segs[12][1], job.segs[n][0])]


def test_on_a_moving_robot_beside_the_line_is_not_split_around():
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    o = t._robots["pode1"]
    _drive(o, w.site.node_pose("P-3"), w.site.node_pose("E-3"))
    before = list(job.segs)
    t._clean_split(t._robots[CLEANER_NAME], job, 12)
    assert job.segs == before and job.splits == []


def test_on_a_line_wholly_beside_the_robot_is_not_split():
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    job.segs[12] = ((0.70, 0.138), (0.60, 0.138))
    before = list(job.segs)
    t._clean_split(t._robots[CLEANER_NAME], job, 12)
    assert job.segs == before and job.splits == []


def test_the_lap_report_names_the_cells_left_by_splits_only_when_on():
    for on in (False, True):
        w = _line_beside_p3(12, clean_split_line=on)
        w.t._clean_lap_report(w.t._robots[CLEANER_NAME], w.job, "here")
        w.out += w.t.take_output()
        detail = w.events("CLEAN_LAP_DONE")[-1].detail
        assert ("robots split off" in detail) == on


def test_off_a_node_a_parked_robot_holds_holds_back_the_line():
    t, c, o = _traffic(other=(0.38, 0.10))
    assert t.grants.force("pode1", [], ["E-2"])
    leg = t._leg(LINE, "clean_line_0", LINE_PTS, None, 0)
    assert t._clean_conflict(c, leg) == "E-2 is held by pode1"


def test_on_a_node_a_parked_robot_holds_still_holds_back_the_line_and_so_does_its_body():
    """쥔 지점 검사는 서 있는 로봇에도 그대로다.
    빼면 d2 seed 4에서 도크를 나오는 로봇 뒤를 막았다."""
    t, c, o = _traffic(other=(0.38, 0.10), clean_parked_static=True)
    assert t.grants.force("pode1", [], ["E-2"])
    leg = t._leg(LINE, "clean_line_0", LINE_PTS, None, 0)
    assert t._clean_conflict(c, leg) == "E-2 is held by pode1"
    t.grants.release_node("pode1", "E-2")
    assert t._clean_conflict(c, leg) == ""
    # 몸 + 여유(clean_conflict_reach_m) 안이면 그대로 막는다
    _place(t, "pode1", (0.38, 0.15))
    assert t._clean_conflict(c, leg) == "pode1 stands near"


def test_on_the_base_of_a_waiting_robot_does_not_hold_back_a_line():
    leg_pts = [(0.9, AISLE_Y), (1.2, AISLE_Y)]
    for on, blocked in ((False, True), (True, False)):
        t, c, o = _traffic(cleaner=(1.0, 0.75), other=(1.9, AISLE_Y), clean_parked_static=on)
        _place(t, "pode1", (1.6, AISLE_Y))
        _drive(o, (1.6, AISLE_Y), (0.7, AISLE_Y), waiting=True)
        why = t._clean_conflict(c, t._leg(LINE, "clean_line_5", leg_pts, None, 5))
        assert ("base passes near" in why) == blocked


def test_on_the_base_of_a_moving_robot_still_holds_back_a_line():
    t, c, o = _traffic(cleaner=(1.0, 0.75), other=(1.9, AISLE_Y), clean_parked_static=True)
    _place(t, "pode1", (1.6, AISLE_Y))
    _drive(o, (1.6, AISLE_Y), (0.7, AISLE_Y))
    why = t._clean_conflict(c, t._leg(LINE, "clean_line_5", [(0.9, AISLE_Y), (1.2, AISLE_Y)],
                                      None, 5))
    assert "base passes near" in why


def test_on_standing_in_a_waiting_robots_way_is_not_a_meeting_but_a_held_node_is():
    for on in (False, True):
        t, c, o = _traffic(cleaner=(1.0, AISLE_Y), other=(1.9, AISLE_Y), clean_parked_static=on)
        _place(t, "pode1", (1.6, AISLE_Y))
        _drive(o, (1.6, AISLE_Y), (0.7, AISLE_Y), waiting=True)
        other, _ = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
        assert (other is None) == on
    assert t.grants.force(CLEANER_NAME, [], ["GAP_S"])
    t.grants.note_waiting("pode1", ("GAP_S",))
    other, why = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is not None and "waits for" in why


def test_on_the_way_to_a_line_goes_round_a_parked_robot():
    """위 넓은 칸: 줄 시작점으로 가는 곧은 길 위에 서 있는 로봇이 있으면, 끔은 겹침(stands near),
    켬은 그 몸 + 여유 밖으로 돌아가는 길을 보낸다."""
    from fleet_core.traffic.zone.cleaning import _path_gap
    spot = (0.36, 0.45)
    for on in (False, True):
        w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
                  params=replace(load_params(), clean_parked_static=on))
        t, job = w.t, w.job
        w.step()
        job.segs = list(t._clean_plan.lines)
        job.segs[1] = ((0.58, 0.45), (0.58, 0.451))
        _place(t, "pode1", spot)
        c = t._robots[CLEANER_NAME]
        c.x, c.y = 0.15, 0.45
        leg = t._line_leg(c, job, 1)
        assert leg is not None
        gap, why = _path_gap(spot, list(leg.points)), t._clean_conflict(c, leg)
        if on:
            assert gap > w.params.clean_conflict_reach_m and why == ""
        else:
            assert why == "pode1 stands near"


def test_on_the_way_home_still_goes_round_a_parked_robot():
    """d2 머리 없는 판 seed 5(12-06): 집으로 가는 곧은 길이 P-2에 선 로봇 옆 0.16 m를 지난다.
    끔은 그 로봇이 쥔 P-2를 돌아가는 길로 바꿔 간다. 켬도 그래야 한다
    (쥔 지점을 안 보면 길을 바꾸지 않고 stands near로 선 채 판이 멈췄다)."""
    for on in (False, True):
        site = load_fleet_map("d2")
        params = replace(load_params(), clean_parked_static=on)
        t = ZoneTraffic(site, params, ["pode2", CLEANER_NAME], lambda: 0.0,
                        cleaners=(CLEANER_NAME,))
        for name, xy in (("pode2", (0.385, 0.147)), (CLEANER_NAME, (0.727, 0.53))):
            t.on_robot_state(name, *xy, 0.0, "IDLE")
        t.tick()
        assert t.grants.node_holder("P-2") == "pode2"
        c, job = t._robots[CLEANER_NAME], t._cleaners[CLEANER_NAME]
        t._clean_cancel(c, job)
        job.leg, job.stage = None, "back"
        assert t._clean_ready(c, t._back_leg(c, job)) is not None, on
