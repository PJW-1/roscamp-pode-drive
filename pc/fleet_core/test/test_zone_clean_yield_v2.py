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
from fleet_core.traffic.zone.cleaning import BACK, BACK_NAV, LINE, LINES, Meet, _first_meet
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
    t._cleaners[CLEANER_NAME].meet = Meet("pode1", (1.0, AISLE_Y), o.route, reached=True)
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
    job = t._cleaners[CLEANER_NAME]
    job.meet = replace(job.meet, name="pode2")
    assert "pode1's base passes near" in t._clean_conflict(c, leg)


def test_on_a_way_that_comes_back_to_the_point_is_not_passed():
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    o = t._robots["pode1"]
    _drive(o, (0.6, AISLE_Y), (1.8, AISLE_Y), (1.8, 0.55), (0.9, 0.55))
    t._cleaners[CLEANER_NAME].meet.route = o.route
    assert t._clean_conflict(c, leg) != ""


def test_on_a_transport_that_never_came_by_the_point_has_not_passed():
    """돌아서 다른 길로 간 로봇: 만남 점에서 멀어졌어도 그 점에 닿은 적이 없으면 지난 것이 아니다."""
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    job = t._cleaners[CLEANER_NAME]
    job.meet.reached = False
    assert "pode1's base passes near" in t._clean_conflict(c, leg)
    # 만남 점에서 arrival_tolerance_m 안에 든 뒤에야 지난 것으로 본다
    _place(t, "pode1", (1.0 + t.params.arrival_tolerance_m + 0.01, AISLE_Y))
    t._clean_track_meet(job)
    assert not job.meet.reached
    _place(t, "pode1", (1.0 + t.params.arrival_tolerance_m - 0.01, AISLE_Y))
    t._clean_track_meet(job)
    assert job.meet.reached
    _place(t, "pode1", (1.45, AISLE_Y))
    assert t._clean_conflict(c, leg) == ""


def test_on_a_new_route_of_the_transport_drops_the_meeting_point():
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    job, o = t._cleaners[CLEANER_NAME], t._robots["pode1"]
    _drive(o, (0.6, AISLE_Y), (1.8, AISLE_Y))
    # 새 경로에는 지난 점을 쓰지 않는다(바로, 그리고 다음 걸음에 지운다)
    assert "pode1's base passes near" in t._clean_conflict(c, leg)
    t._clean_track_meet(job)
    assert job.meet is None
    t, c, leg = _passed_east(1.45, clean_resume_pass_m=0.30)
    job = t._cleaners[CLEANER_NAME]
    t._robots["pode1"].route = None
    t._clean_track_meet(job)
    assert job.meet is None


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
            assert meet.name == "pode1" and math.dist(meet.point, w.pos["pode1"]) < 1e-6
            assert meet.route is t._robots["pode1"].route and not meet.reached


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
    p3, reach = w.site.node_pose("P-3"), w.params.clean_split_reach_m
    a, b = w.t._clean_plan.lines[12]
    assert w.job.leg is not None and w.job.leg.kind == LINE and w.job.leg.line == 12
    end = w.job.segs[12][1]
    assert w.job.segs[12][0] == a and reach < math.dist(end, p3) < reach + 0.01
    # 나가며 지난 줄 0도 P-3 둘레에서 잘린다: 줄 12의 나눔만 본다
    split = [e for e in w.events("CLEAN_LINE_SPLIT") if e.detail.startswith("line 12:")]
    assert len(split) == 1 and "pode1" in split[0].detail and "cells" in split[0].detail
    # 뒤 조각은 없다(로봇이 줄 끝 옆): 건너뛴 조각은 자른 점부터 줄 끝까지
    assert w.job.splits[-1] == (end, b)
    assert len(w.job.segs) == len(w.t._clean_plan.lines)


def test_on_a_line_starting_beside_the_robot_starts_past_it():
    w = _line_beside_p3(13, clean_split_line=True)
    p3, reach = w.site.node_pose("P-3"), w.params.clean_split_reach_m
    a, b = w.t._clean_plan.lines[13]
    start = w.job.segs[13][0]
    assert w.job.segs[13][1] == b and reach < math.dist(start, p3) < reach + 0.01
    assert w.job.splits[-1] == (a, start)


def test_on_a_robot_in_the_middle_leaves_both_ends_to_clean():
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    p3 = w.site.node_pose("P-3")
    a, b = (0.20, p3[1] + 0.05), (1.10, p3[1] + 0.05)
    job.segs[12] = (a, b)
    job.queue = [12, 0]
    t._clean_split(t._robots[CLEANER_NAME], job, 12)
    n = len(t._clean_plan.lines)
    assert job.queue == [12, n, 0]
    assert job.segs[12][0] == a and job.segs[n][1] == b
    reach = w.params.clean_split_reach_m
    for q in (job.segs[12][1], job.segs[n][0]):
        assert reach < math.dist(q, p3) < reach + 0.01
    assert job.splits == [(job.segs[12][1], job.segs[n][0])]


def _split_around_p3(**changes):
    """pode1이 P-3에 서 있고, 줄 12를 P-3 옆을 지나는 긴 줄로 바꾼다(나누면 앞 · 뒤 두 조각)."""
    params = replace(load_params(), clean_split_line=True, clean_static_obstacle=True,
                     clean_obstacle_skip_rest=True, **changes)
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=params)
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    p3 = w.site.node_pose("P-3")
    job.segs[12] = ((0.20, p3[1] + 0.05), (1.10, p3[1] + 0.05))
    job.queue = [12, 0]
    return w, t, job, len(t._clean_plan.lines)


def test_on_the_back_piece_of_a_line_sent_again_keeps_the_body_check():
    # TT-75 v3 합침: 다시 보는 미룬 줄을 나누면 뒤 조각도 몸 틈 검사를 받아, 알려진 장애물 몸 틈 안이면
    # 보내지 않는다(실제 줄 고르기 _clean_line으로 본다)
    w, t, job, n = _split_around_p3()
    p3y = w.site.node_pose("P-3")[1] + 0.05
    job.resend = {12}
    job.bodies = [(0.30, p3y), (1.00, p3y)]  # 앞 조각과 뒤 조각 위에 하나씩
    m = t._robots[CLEANER_NAME]
    m.x, m.y = job.segs[12][0]
    # 바꾼 줄은 청소 격자 빈칸 밖이라 길 찾기 대신 곧은 다리로 둔다(줄 고르기 차례만 본다)
    t._line_leg = lambda m, job, k: t._leg(LINE, f"clean_line_{k}", [(m.x, m.y), *job.segs[k]],
                                           None, k)
    t._clean_line(m, job, w.now)
    notes = [o.detail for o in t.take_output() if getattr(o, "code", "") == "CLEAN_OBSTACLE"]
    assert any(d.startswith("line 12: ") and "within the body gap" in d for d in notes)
    assert any(d.startswith(f"line {n}: ") and "within the body gap" in d for d in notes)
    assert {r.what for r in job.rests} == {"line 12", f"line {n}"}


def test_on_the_back_piece_of_a_retry_line_is_still_a_retry():
    # 이미 다시 시도 줄(job.retry)을 나누면 뒤 조각도 다시 시도 줄이다: 다시 막히면 못 덮은 칸(lost)으로,
    # 미루기 한도를 넘겨도 다음 바퀴로 넘기지 않는다
    from fleet_core.traffic.zone.cleaning import Rest
    w, t, job, n = _split_around_p3()
    m = t._robots[CLEANER_NAME]
    job.retry[12] = Rest("line 5", job.segs[12], 10)
    t._clean_split(m, job, 12)
    assert job.queue == [12, n, 0] and job.retry.get(n) is job.retry[12]
    t._clean_body_skip(m, job, n, "test")
    assert [r.what for r in job.lost] == [f"line {n} (retry of line 5)"] and job.rests == []
    job.deferrals[n] = w.params.clean_defer_limit
    t._clean_defer(m, job, n, "test")
    assert n in job.skipped and len(job.lost) == 2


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


# ---- G9b 고침(12-07): 줄 나누기 둘레를 몸 틈으로, 접힌 줄 다리 ----
MAIN_GAP_M = 0.1063  # 1단계 p3park 기준선 판 최소 몸 틈(results/2026-12-06/cleaner_yield_gz 8.3절)


def test_the_split_reach_keeps_the_main_body_gap_whichever_way_the_bodies_turn():
    p = load_params()
    assert p.clean_split_reach_m - 2 * p.footprint_radius_m >= MAIN_GAP_M


def test_on_the_ends_of_the_split_pieces_beside_p3_are_out_of_the_split_reach():
    for k in (12, 13):
        w = _line_beside_p3(k, clean_split_line=True)
        p3, reach = w.site.node_pose("P-3"), w.params.clean_split_reach_m
        for q in w.job.segs[k]:
            assert math.dist(q, p3) > reach - 1e-6, (k, q)


def test_on_line_0_is_cut_short_of_a_robot_standing_at_p3():
    # 1단계 p3park 기준선 판 최솟값은 줄 0 동쪽 끝(P-3 중심 0.22 m)에서 났다: 이 둘레로는 그 끝도 자른다
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    t._clean_split(t._robots[CLEANER_NAME], job, 0)
    p3 = w.site.node_pose("P-3")
    assert math.dist(job.segs[0][1], p3) > w.params.clean_split_reach_m - 1e-6


def test_on_the_way_between_pieces_keeps_the_split_reach_round_a_parked_robot():
    from fleet_core.traffic.zone.cleaning import _path_gap
    w = _line_beside_p3(12, clean_split_line=True, clean_parked_static=True)
    t, job = w.t, w.job
    p3, reach = w.site.node_pose("P-3"), w.params.clean_split_reach_m
    c = t._robots[CLEANER_NAME]
    c.x, c.y = job.segs[12][1]  # 줄 12 조각 끝에서 줄 13 조각으로
    t._clean_split(c, job, 13)
    leg = t._line_leg(c, job, 13)
    assert leg is not None and _path_gap(p3, list(leg.points)) > reach - t._clean_plan.grid.res


def _fold_world(on):
    """1단계 fleet8 stage1_1 · 3 꼴: 줄 8 끝(0.709, 0.532)에서 줄 11(동 -> 서)을 보낸다."""
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=on))
    t, job = w.t, w.job
    w.step()
    job.segs = list(t._clean_plan.lines)
    c = t._robots[CLEANER_NAME]
    c.x, c.y = 0.709, 0.532
    return t, job, c


def _on_line_m(pts, a, b, tol=0.025, step=0.005):
    """꺾은선 pts에서 줄 a-b 위(tol 안, a · b 끝 tol 밖)를 지나는 길이."""
    from fleet_core.traffic.zone.cleaning import _path_gap
    out = 0.0
    for p, q in zip(pts, pts[1:]):
        n = max(1, int(math.dist(p, q) / step))
        for i in range(n):
            x = (p[0] + (q[0] - p[0]) * (i + 0.5) / n, p[1] + (q[1] - p[1]) * (i + 0.5) / n)
            if (_path_gap(x, [a, b]) <= tol and math.dist(x, a) > tol and math.dist(x, b) > tol):
                out += math.dist(p, q) / n
    return out


def test_off_the_way_to_a_far_line_start_still_folds_over_the_line():
    t, job, c = _fold_world(False)
    a, b = job.segs[11]
    leg = t._line_leg(c, job, 11)
    assert _on_line_m(list(leg.points[:-1]), a, b) > 0.3


def test_on_the_way_to_a_far_line_start_does_not_fold_over_the_line():
    t, job, c = _fold_world(True)
    a, b = t._clean_plan.lines[11]
    leg = t._line_leg(c, job, 11)
    assert leg is not None and leg.line == 11
    # 줄로 가는 길은 줄 위를 지나지 않고, 마지막 구간이 줄 전체를 한 번 지난다
    assert _on_line_m(list(leg.points[:-1]), a, b) < 0.05
    assert {leg.points[-2], leg.points[-1]} == {a, b}
    assert set(job.segs[11]) == {a, b} and job.segs[11][0] == leg.points[-2]


def test_on_a_flipped_line_keeps_no_progress_until_its_new_start_is_reached():
    # 뒤집은 줄도 시작점 닿음 검사를 받는다: 새 시작점 b로 가다 거두면 진행점 0(줄 위를 지나도)
    t, job, c = _fold_world(True)
    t._line_leg(c, job, 11)
    assert t._reach_guard(job, 11)


def test_on_a_short_line_wholly_inside_the_split_reach_waits():
    # 둘레 안에 다 드는 줄은 나누지 못한다: clean_conflict_reach_m 밖이어도 보내지 않고 기다린다
    # (clean_parked_static 켬이면 줄로 가는 길 찾기가 둘레에 막혀 미룬다)
    w = _line_beside_p3(12, clean_split_line=True)
    t, job = w.t, w.job
    p3 = w.site.node_pose("P-3")
    t._clean_cancel(t._robots[CLEANER_NAME], job)
    job.leg = None
    seg = ((0.78, 0.2375), (0.86, 0.2375))  # 줄 13 축 위, P-3 동쪽
    assert all(w.params.clean_conflict_reach_m < math.dist(q, p3) < w.params.clean_split_reach_m
               for q in seg)
    job.segs[12] = seg
    job.queue = [12] + [i for i in job.queue if i != 12]
    w.pos[CLEANER_NAME] = (1.2625, 0.2375)
    w.out += t.take_output()
    w.step()
    assert job.leg is None or job.leg.line != 12
    assert any("pode1 stands near" in e.detail for e in w.events("CLEAN_LINE_WAIT"))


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


def test_on_the_base_of_a_robot_waiting_at_a_base_end_still_holds_back_a_line():
    """서 있음은 goal 없이 주차 자리(P-*)에 선 로봇만이다(12-06 결정).
    base 끝에서 기다리는 로봇은 달리는 로봇 규칙을 따른다."""
    leg_pts = [(0.9, AISLE_Y), (1.2, AISLE_Y)]
    for on, blocked in ((False, True), (True, True)):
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


def test_on_standing_in_the_way_of_a_robot_waiting_at_a_base_end_is_still_a_meeting():
    for on in (False, True):
        t, c, o = _traffic(cleaner=(1.0, AISLE_Y), other=(1.9, AISLE_Y), clean_parked_static=on)
        _place(t, "pode1", (1.6, AISLE_Y))
        _drive(o, (1.6, AISLE_Y), (0.7, AISLE_Y), waiting=True)
        other, _ = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
        assert other is not None
    assert t.grants.force(CLEANER_NAME, [], ["GAP_S"])
    t.grants.note_waiting("pode1", ("GAP_S",))
    other, why = t._clean_meeting(c, t._cleaners[CLEANER_NAME])
    assert other is not None and "waits for" in why


def test_on_only_a_robot_without_a_goal_at_a_parking_spot_is_static():
    t, c, o = _traffic(other=(0.38, 0.10), clean_parked_static=True)
    assert o.node == "P-2" and t._static(o)
    _place(t, "pode1", (0.36, 0.45))  # goal 없이 주차 자리 밖
    assert not t._static(o)
    _place(t, "pode1", (0.38, 0.10))
    _drive(o, (0.38, 0.10), (0.38, 0.24))  # 주차 자리에 있어도 goal이 있으면
    assert not t._static(o)
    t2, _, o2 = _traffic(other=(0.38, 0.10))
    assert not t2._static(o2)


def test_on_the_way_to_a_line_goes_round_a_parked_robot():
    """d2 P-2에 goal 없이 선 로봇: 줄 시작점으로 가는 곧은 길이 그 옆을 지나면 끔은 그 로봇이 쥔
    P-2로 막히고, 켬은 그 몸 + 여유 밖으로 돌아가는 길을 보낸다."""
    from fleet_core.traffic.zone.cleaning import _path_gap
    site, spot = load_fleet_map("d2"), (0.38, 0.15)
    for on in (False, True):
        params = replace(load_params(), clean_parked_static=on)
        t = ZoneTraffic(site, params, ["pode2", CLEANER_NAME], lambda: 0.0,
                        cleaners=(CLEANER_NAME,))
        for name, xy in (("pode2", spot), (CLEANER_NAME, (0.727, 0.53))):
            t.on_robot_state(name, *xy, 0.0, "IDLE")
        t.tick()
        c, job = t._robots[CLEANER_NAME], t._cleaners[CLEANER_NAME]
        t._clean_cancel(c, job)
        job.leg = None
        job.segs = list(t._clean_plan.lines)
        job.segs[1] = ((0.62, 0.27), (0.62, 0.271))
        c.x, c.y = 0.15, 0.27
        leg = t._line_leg(c, job, 1)
        assert leg is not None
        gap, why = _path_gap(spot, list(leg.points)), t._clean_conflict(c, leg)
        if on:
            assert gap > params.clean_conflict_reach_m and why == ""
        else:
            assert why == "P-2 is held by pode2"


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


# ---- Codex 1차(12-06) ----
def test_on_a_homing_cleaner_yields_to_a_robot_waiting_at_a_base_end_for_a_node_it_holds():
    """v7 seed 13(네 가지 모두 켬)의 꼴: 집으로 가던 청소 로봇이 지점을 쥐고 서고, route가 있는
    pode1이 base 끝에서 그 지점을 기다렸다. 두 구조(경로 없는 로봇 · 띠)가 모두 건너뛰어 판이 멈췄다.
    여기서는 비킬 점이 있는 GAP_S로 본다(Q1 모퉁이에는 띠 밖 점이 없다)."""
    on = {"clean_meet_eta_s": 8.0, "clean_resume_pass_m": 0.30, "clean_split_line": True,
          "clean_parked_static": True}
    gap_s, e3 = (1.12, 0.22), (0.64, 0.24)
    t, c, o = _traffic(cleaner=gap_s, other=e3, **on)
    job = t._cleaners[CLEANER_NAME]
    assert t.grants.force(CLEANER_NAME, [], ["GAP_S"])
    _drive(o, e3, gap_s, (1.66, 0.15), waiting=True)
    t.grants.note_waiting("pode1", ("GAP_S",))
    job.homing, job.stage = True, BACK
    t._clean_idle_meeting(c, job)
    assert job.away_from == "pode1" and job.leg is not None and job.goal_id is not None


def _home_leg_in_the_aisle(limit, at_x, kind=BACK):
    """집으로 가는 다리가 가운데 통로를 서쪽으로 가는 중이고, pode1이 at_x에서 서쪽으로 온다."""
    t, c, o = _traffic(cleaner=(1.0, AISLE_Y), other=(1.9, AISLE_Y), clean_meet_eta_s=limit)
    job = t._cleaners[CLEANER_NAME]
    _place(t, "pode1", (at_x, AISLE_Y))
    _drive(o, (at_x, AISLE_Y), (0.3, AISLE_Y))
    job.homing, job.stage = True, BACK
    t._clean_send(c, job, t._leg(kind, "P-1", [(1.0, AISLE_Y), (0.4, AISLE_Y)], 0.0))
    t.take_output()
    return t, c, job


def test_on_a_home_leg_let_go_while_the_transport_was_far_is_pulled_when_it_comes_near():
    p = load_params()
    speed = eta_speed(p, NAV_GOAL)
    reach = p.clean_conflict_reach_m
    # 멀 때: 겹치는 곳까지 limit보다 오래 걸린다
    t, c, job = _home_leg_in_the_aisle(1.0, 1.0 + reach + 2.0 * speed)
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is not None
    # 가까워지면(limit 안) 끔과 같이 그 다리를 거둔다
    _place(t, "pode1", (1.0 + reach + 0.5 * speed, AISLE_Y))
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is None and job.homing
    assert any(getattr(e, "code", "") == "CLEAN_HOME_PULLED" and "pode1" in e.detail
               for e in t.take_output())


def test_off_a_home_leg_in_flight_is_not_pulled():
    t, c, job = _home_leg_in_the_aisle(0.0, 1.4)
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is not None


def test_the_first_meet_is_never_later_than_the_real_entry():
    """표본 사이에서 닿으면 앞 표본(닿기 전)을 돌려준다: 실제 들어오는 곳보다 늦지 않다."""
    band, reach, step = [(0.0, 0.0), (1.0, 0.0)], 0.10, 0.07
    s = _first_meet(band, [(0.53, 0.0)], reach, step)
    assert 0.43 - step <= s <= 0.43 + 1e-9


def _split_back_piece():
    """P-3 옆 줄을 나눈 뒤의 뒤 조각 n(clean_obstacle_skip_rest는 끔)."""
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"},
              params=replace(load_params(), clean_split_line=True))
    t, job = w.t, w.job
    w.step()
    c = t._robots[CLEANER_NAME]
    t._clean_cancel(c, job)
    job.leg = None
    job.segs = list(t._clean_plan.lines)
    p3 = w.site.node_pose("P-3")
    # 뒤 조각이 0.2 m보다 길게(줄 나누기 둘레 clean_split_reach_m 밖)
    job.segs[12] = ((0.20, p3[1] + 0.05), (1.25, p3[1] + 0.05))
    job.queue = [12, 0]
    t._clean_split(c, job, 12)
    n = len(t._clean_plan.lines)
    a, b = job.segs[n]
    return w, t, job, c, n, a, b


def test_on_a_split_piece_cancelled_before_its_start_keeps_all_of_it():
    w, t, job, c, n, a, b = _split_back_piece()
    c.x, c.y = w.at(a, b, 0.2)  # 시작점에 닿기 전, 가는 길이 조각 축 위를 지난다
    t._clean_send(c, job, t._leg(LINE, f"clean_line_{n}", [(c.x, c.y), b], None, n))
    assert not job.line_reached
    t._clean_cancel(c, job)
    t._clean_requeue(c, job)
    assert job.segs[n] == (a, b) and n not in job.done and job.queue[0] == n


def test_on_a_split_piece_started_from_its_start_keeps_its_progress():
    w, t, job, c, n, a, b = _split_back_piece()
    c.x, c.y = a
    t._clean_send(c, job, t._leg(LINE, f"clean_line_{n}", [a, b], None, n))
    assert job.line_reached
    c.x, c.y = w.at(a, b, 0.2)
    t._clean_cancel(c, job)
    t._clean_requeue(c, job)
    assert math.dist(job.segs[n][0], w.at(a, b, 0.2)) < 1e-6


# ---- Codex 2차(12-06) ----
def test_on_a_home_leg_sent_as_a_nav_goal_is_pulled_too():
    """막혀서 Nav2 goal(BACK_NAV)로 다시 보낸 집 다리도 같은 시간 문턱으로 보냈으니 같이 거둔다."""
    p = load_params()
    speed, reach = eta_speed(p, NAV_GOAL), p.clean_conflict_reach_m
    t, c, job = _home_leg_in_the_aisle(1.0, 1.0 + reach + 0.5 * speed, kind=BACK_NAV)
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is None and job.homing
    assert any(getattr(e, "code", "") == "CLEAN_HOME_PULLED" for e in t.take_output())


def test_on_after_a_pulled_home_leg_the_robot_passed_a_far_new_meeting_does_not_pull_again():
    """다리를 거두게 한 로봇이 지나가면 yield_for를 지운다.
    안 지우면 그 로봇의 먼 새 길도 곧 만남으로 보았다."""
    p = load_params()
    speed, reach = eta_speed(p, NAV_GOAL), p.clean_conflict_reach_m
    t, c, job = _home_leg_in_the_aisle(1.0, 1.0 + reach + 0.5 * speed)
    o = t._robots["pode1"]
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is None and job.yield_for == "pode1"
    # 그 로봇은 지나가 남쪽 아래 통로에 있다(청소 로봇은 그 길 밖)
    _place(t, "pode1", (1.66, 0.15))
    _drive(o, (1.66, 0.15), (1.9, 0.15))
    t._clean_watch_meeting(c, job, 0.0)
    assert job.yield_for == ""
    # 같은 로봇이 멀리서 다시 통로로 온다: 끔과 같이 시간으로 보아 다리를 두고 간다
    far = 1.0 + reach + 2.0 * speed
    _place(t, "pode1", (far, AISLE_Y))
    _drive(o, (far, AISLE_Y), (0.3, AISLE_Y))
    t._clean_send(c, job, t._leg(BACK, "P-1", [(1.0, AISLE_Y), (0.4, AISLE_Y)], 0.0))
    t._clean_watch_meeting(c, job, 0.0)
    assert job.goal_id is not None


def test_off_a_homing_cleaner_keeps_yield_for():
    """끔이면 집으로 가는 동안 yield_for를 건드리지 않는다(바탕과 같다)."""
    t, c, job = _home_leg_in_the_aisle(0.0, 1.66)
    job.yield_for = "pode1"
    _place(t, "pode1", (1.66, 0.15))
    _drive(t._robots["pode1"], (1.66, 0.15), (1.9, 0.15))
    t._clean_watch_meeting(c, job, 0.0)
    assert job.yield_for == "pode1"


def test_the_first_meet_between_samples_on_a_long_segment_is_within_one_sample():
    """1 m 구간에서 표본(2.5 cm) 사이에서만 닿아도 실제 드는 곳에서 한 표본 안(늦지 않게)이다."""
    band, reach, step = [(0.0, 0.0), (1.0, 0.0)], 0.10, 0.025
    point = (0.4375, 0.09999)
    entry = point[0] - math.sqrt(reach ** 2 - point[1] ** 2)
    s = _first_meet(band, [point], reach, step)
    assert s is not None and entry - step <= s <= entry + 1e-9
    # 두 번째 구간에서 닿으면 앞 구간 길이를 더한다
    s2 = _first_meet([(-0.5, 0.0), *band], [point], reach, step)
    assert entry + 0.5 - step <= s2 <= entry + 0.5 + 1e-9
