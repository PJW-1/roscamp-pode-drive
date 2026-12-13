"""청소 로봇 틈 빠져나가기(clean_escape_path, 시뮬 전용 · 기본 끔)와 막다른 줄 규칙 끄기(clean_predict_dead_end).

v7 Q1 · Q2 옆 구석: 청소 로봇이 Q1을 쥐고 구석(1.6625, 0.2875)에 섰고, 운반 pode1은 Q2에 서서 Q1을 기다린다
(남은 route Q2 -> Q1 -> W). 비킬 곳도 집으로 갈 길도 없어 둘 다 선다(12-14 Gazebo · probe).
길을 주면 남쪽 진열대 동쪽 끝과 WORK_DOCK 사이 틈(20.6 cm)으로 북쪽 가운데 통로로 빠져나간다.
"""
from __future__ import annotations

import math
from dataclasses import replace
from itertools import pairwise

import pytest
from fleet_core.common.params import load_params
from fleet_core.fleet_map.geometry import segment_rect_distance
from fleet_core.traffic.zone.cleaning import BACK, ESCAPE, LINE
from fleet_core.traffic.zone.routes import Route
from test_zone_clean_predict import POCKET, _bound_for_w
from test_zone_cleaning import CLEANER_NAME, World

# 틈 아래 빈칸 -> 틈 가운데 북쪽 -> 가운데 통로 동쪽 -> 가운데 통로
GAP_PATH = [[1.675, 0.3375], [1.677, 0.47], [1.60, 0.5375], [1.45, 0.5375]]
TRAP = (1.6625, 0.2875)
SHELF = (1.264, 0.364, 1.574, 0.404)
DOCK = (1.78, 0.395, 1.98, 0.63)


def _trap(path=(), starts=None, **changes):
    """구석에 갇힌 장면. 나가기를 끝낸 청소 로봇을 구석에 두고 Q1을 쥐게 한 뒤 pode1이 Q1을 기다린다."""
    params = replace(load_params(), clean_escape_path=[list(p) for p in path], **changes)
    w = World(starts or {"pode1": "Q2", CLEANER_NAME: "P-1"}, params=params)
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    w.step()
    w.finish(w.moves()[-1].goal_id)  # 첫 줄은 끝냈다
    w.pos[CLEANER_NAME] = TRAP
    t, site = w.t, w.site
    assert t.grants.take(CLEANER_NAME, [], ["Q1"])
    t._robots["pode1"].route = Route("W", [site.edge("Q2", "Q1"), site.edge("Q1", "W")])
    t.grants.note_waiting("pode1", ("Q1",))
    return w


def _run(w, seconds):
    for _ in range(round(seconds / 0.1)):
        w.step()


def _escape_moves(w):
    return [o for o in w.moves() if o.target_id == "clean_escape"]


# ---- 기본값: 끔. 갇힌 채 선다(지금 동작) ----
def test_defaults_are_off():
    p = load_params()
    assert p.clean_escape_path == [] and p.clean_predict_dead_end is True


def test_without_a_path_the_trap_stays_stuck():
    w = _trap()
    _run(w, 20.0)
    assert w.events("CLEAN_STUCK") and not w.events("CLEAN_ESCAPE")
    assert not _escape_moves(w)
    assert w.t.grants.node_holder("Q1") == CLEANER_NAME


@pytest.mark.parametrize("bad", [[[1.0, 0.5]], [[1.0]], [[1.0, "a"], [1.0, 0.5]],
                                 [[1.0, math.nan], [1.0, 0.5]], [[True, 0.5], [1.0, 0.5]], "x"])
def test_a_bad_escape_path_is_refused(bad):
    with pytest.raises(ValueError, match="clean_escape_path"):
        replace(load_params(), clean_escape_path=bad)


# ---- 길 값 확인: 진열대에서 몸 반지름 + 1 cm, WORK_DOCK에는 1 cm보다 깊이 들지 않는다 ----
def test_the_gap_path_keeps_clear_of_the_shelf_and_the_dock():
    p = load_params()
    pts = [tuple(q) for q in GAP_PATH]
    segs = list(pairwise(pts))
    assert min(segment_rect_distance(a, b, SHELF) for a, b in segs) >= p.footprint_radius_m + 0.01
    # 도크 사각형 안으로 든 깊이(밖이면 0)
    depth = max(max(0.0, q[0] - DOCK[0]) if DOCK[1] <= q[1] <= DOCK[3] else 0.0 for q in pts)
    assert depth <= 0.01
    assert min(segment_rect_distance(a, b, DOCK) for a, b in segs) > 0.0


# ---- 길을 주면 틈으로 빠져나가고, 다리가 끝날 때까지 Q1을 쥔다 ----
def test_the_trapped_cleaner_escapes_through_the_gap_and_keeps_q1_until_the_leg_ends():
    w = _trap(GAP_PATH)
    _run(w, 3.0)  # 로봇이 움직이지 않는 시험이라 멈춤 감시(stall_s) 전에 본다
    assert not w.events("CLEAN_STUCK")
    events = w.events("CLEAN_ESCAPE")
    assert len(events) == 1 and events[0].level == "INFO"
    assert events[0].detail.startswith("escapes through the gap to (1.450, 0.537) for pode1: ")
    sent = _escape_moves(w)
    assert len(sent) == 1
    move = sent[0]
    pts = [(x, y) for x, y, _ in move.path]
    assert pts[0] == TRAP and pts[-3:] == [tuple(q) for q in GAP_PATH[1:]]
    job = w.job
    assert job.leg.kind == ESCAPE and job.homing and job.stage == BACK
    assert "Q1" in job.leg.nodes
    # 틈을 지나 가운데 통로까지: 지나는 동안 Q1(과 다리가 쥔 지점)을 놓지 않는다
    for q in pts[1:]:
        w.pos[CLEANER_NAME] = q
        w.step()
        assert w.t.grants.node_holder("Q1") == CLEANER_NAME
    w.finish(move.goal_id)
    assert w.t.grants.node_holder("Q1") == ""
    assert job.leg is None and job.homing and job.stage == BACK
    # pode1은 Q1을 받을 수 있고, 청소 로봇은 가운데 통로에서 집으로 가는 다리를 새로 짠다
    assert w.t.grants.take("pode1", [], ["Q1"])
    w.step()
    back = [o for o in w.moves() if o.goal_id != move.goal_id and o.goal_id > move.goal_id]
    assert back and back[-1].path[0][:2] == pts[-1]
    assert w.job.leg.kind == BACK


def test_an_escape_that_fails_midway_keeps_q1_and_goes_on_from_where_it_stopped():
    w = _trap(GAP_PATH)
    _run(w, 1.0)
    move = _escape_moves(w)[0]
    mid = (1.677, 0.42)  # 틈 안
    w.pos[CLEANER_NAME] = mid
    w.step()
    w.finish(move.goal_id, success=False, reason="NAV_ABORTED")
    assert w.t.grants.node_holder("Q1") == CLEANER_NAME  # 틈 안에서 놓지 않는다
    _run(w, w.params.move_retry_wait_s + 0.5)
    again = _escape_moves(w)
    assert len(again) == 2
    pts = [(x, y) for x, y, _ in again[-1].path]
    assert pts[0] == mid and pts[-2:] == [tuple(q) for q in GAP_PATH[2:]]
    assert w.t.grants.node_holder("Q1") == CLEANER_NAME


# ---- 막는 경우 ----
def test_no_escape_while_another_robot_is_docked_at_w():
    w = _trap(GAP_PATH, starts={"pode1": "Q2", "pode2": "W", CLEANER_NAME: "P-1"})
    _run(w, 20.0)
    assert not w.events("CLEAN_ESCAPE") and w.events("CLEAN_STUCK")
    me = w.t._robots[CLEANER_NAME]
    leg, why = w.t._clean_escape_leg(me, w.job)
    assert leg is None and why == "pode2 is in WORK_DOCK"


def test_no_escape_while_a_robot_comes_from_m_e_toward_the_gap():
    """갇힌 순간(집 다리를 못 보냄)에 pode2가 가운데 통로를 동쪽으로 달려 M_E를 지나 Q2로 간다.
    시험 장면에서 손으로 넣은 route는 tick의 goal 감시와 맞지 않아 tick 없이 빠져나가기만 부른다."""
    w = _trap(GAP_PATH, starts={"pode1": "Q2", "pode2": "P-3", CLEANER_NAME: "P-1"})
    site, t, other = w.site, w.t, w.t._robots["pode2"]
    other.x, other.y = 1.10, 0.55
    other.route = Route("Q2", [site.edge("O_IN", "M_E"), site.edge("M_E", "Q2")])
    me, job = t._robots[CLEANER_NAME], w.job
    me.x, me.y = TRAP
    job.homing = True
    # 다른 까닭(가까움)이 아니라 곧 지날 띠로 막는다: pode2는 길에서 clean_conflict_reach_m 밖이다
    assert min(math.dist((1.10, 0.55), tuple(q)) for q in GAP_PATH) > w.params.clean_conflict_reach_m
    leg, why = t._clean_escape_leg(me, job)
    assert leg is None and why.startswith("meets pode2's next ")
    assert not t._clean_escape(me, job)
    w.out += t.take_output()
    assert not w.events("CLEAN_ESCAPE") and not _escape_moves(w)
    assert t.grants.node_holder("Q1") == CLEANER_NAME
    # pode2가 가는 곳이 없으면 같은 자리에서도 빠져나간다(띠 검사만 막았다)
    other.route = None
    assert t._clean_escape_leg(me, job)[0] is not None


def test_no_escape_far_from_the_start_of_the_path():
    w = _trap(GAP_PATH)
    me = w.t._robots[CLEANER_NAME]
    me.x, me.y = 1.30, 0.24  # 아래 통로 가운데: 길 첫 점에서 0.30 m 넘게
    leg, why = w.t._clean_escape_leg(me, w.job)
    assert leg is None and why


# ---- clean_predict_dead_end: 끄면 막다른 줄 규칙(dba1b390c)을 보지 않는다 ----
@pytest.mark.parametrize(("dead_end", "why"), [(True, "ends on pode1's way, its base passes near"),
                                                (False, "")])
def test_the_dead_end_rule_can_be_turned_off(dead_end, why):
    params = replace(load_params(), clean_conflict="predict", clean_predict_dead_end=dead_end)
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, params=params)
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    w.pos[CLEANER_NAME] = w.job.segs[9][1]
    _bound_for_w(w, granted=2)
    me = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[POCKET]
    leg = w.t._leg(LINE, f"clean_line_{POCKET}", [(me.x, me.y), a, b], None, POCKET)
    assert w.t._clean_predict_conflict(me, leg) == why


# ---- Codex 검토(12-14): 갇힌 로봇도 도크 안에 서 있으면 막고, 멈춘 빠져나가기는 집 다리보다 먼저 잇는다 ----
def test_a_robot_waiting_for_q1_still_blocks_when_it_stands_in_the_dock():
    w = _trap(GAP_PATH)
    t, other = w.t, w.t._robots["pode1"]
    other.x, other.y = w.site.node_pose("W")
    me = t._robots[CLEANER_NAME]
    me.x, me.y = TRAP
    leg, why = t._clean_escape_leg(me, w.job)
    assert leg is None and why == "pode1 is in WORK_DOCK"


def test_an_interrupted_escape_resumes_before_a_home_leg():
    w = _trap(GAP_PATH)
    _run(w, 1.0)
    move = _escape_moves(w)[0]
    mid = (1.677, 0.42)
    w.pos[CLEANER_NAME] = mid
    w.step()
    w.finish(move.goal_id, success=False, reason="NAV_ABORTED")
    t, job = w.t, w.job
    homes = []
    t._back_leg = lambda m, j, leaving="": homes.append(1) or t._leg(BACK, "E-1", [(m.x, m.y), (1.45, 0.5375)], None)
    _run(w, w.params.move_retry_wait_s + 0.5)
    assert len(_escape_moves(w)) == 2 and job.leg.kind == ESCAPE
    assert not homes
    assert t.grants.node_holder("Q1") == CLEANER_NAME
