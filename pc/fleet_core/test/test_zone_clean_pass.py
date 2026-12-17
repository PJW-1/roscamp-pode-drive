"""clean_pass_held: 운반 로봇이 쥔 지점에 걸리는 줄도, 그 로봇이 오기 전에 닦고 빠질 수 있으면 먼저 닦는다.

장면: pode1이 O_OUT에서 Q2를 쥐고 남쪽 통로로 온다(길 O_OUT → E-3 → Q2). 줄 10은 (1.748, 0.288)-(1.663, 0.288)이라
Q1 · Q2 둘레에 짧게 걸린다.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from fleet_core.traffic.mission import DOCKING
from fleet_core.traffic.zone.cleaning import LINE, YIELD, _path_gap
from fleet_core.traffic.zone.robots import Dispatch, Goal
from fleet_core.traffic.zone.routes import Route
from test_zone_clean_wait_holder import _head, _ready
from test_zone_cleaning import CLEANER_NAME

LINE_10 = 10


def _coming(at="O_OUT", on=True, k=LINE_10, **over):
    """pode1은 at에 있고 Q2를 쥔 채 온다. 청소 로봇은 줄 k의 시작점에 서서 줄 k를 고를 차례다."""
    w = _ready(clean_pass_held=on, **over)
    t, site = w.t, w.site
    _head(w, k)
    w.pos[CLEANER_NAME] = w.job.segs[k][0]
    _face_west(w)
    _to_q2(w, at)
    w.report(CLEANER_NAME)
    w.report("pode1")
    assert t.grants.node_holder("Q2") == "pode1"
    assert _path_gap(site.node_pose("Q2"), w.job.segs[k]) <= w.params.clean_reach_m
    return w


def _face_west(w):
    """청소 로봇은 줄 방향(서쪽)을 보고 있다고 알린다."""
    def report(name=CLEANER_NAME, obstacle=None):
        yaw = math.pi if name == CLEANER_NAME else 0.0
        t.on_robot_state(name, *w.pos[name], yaw, w.state[name], obstacle=obstacle)
    t, w.report = w.t, report


def _to_q2(w, at):
    t, site, m = w.t, w.site, w.t._robots["pode1"]
    w.pos["pode1"] = site.node_pose(at) if isinstance(at, str) else at
    edges = [site.edge("O_OUT", "E-3"), site.edge("E-3", "Q2")]
    if at != "O_OUT":
        edges = edges[1:]
    m.route = Route("Q2", edges, granted=len(edges), sent=len(edges))
    m.goal = Goal("move", 900, len(edges), "Q2", "nav_goal")
    m.phase, m.dest = "TO_WORK", t._work
    m.dispatch = Dispatch(77, t._work)
    assert t.grants.force("pode1", [], ["Q2"])


def _pick(w):
    return w.t._clean_line(w.t._robots[CLEANER_NAME], w.job, w.t._clock())


def _events(w, code):
    return [e for e in w.t._out if getattr(e, "code", "") == code]


def _send(w):
    """다음 차례에 줄을 보내고, 로봇이 움직이기 시작한 것으로 둔다."""
    w.step()
    assert w.job.leg is not None and w.job.leg.kind == LINE and w.job.leg.passing == ("pode1",)
    w.state[CLEANER_NAME] = "MOVING"


def test_off_by_default():
    p = load_params()
    assert p.clean_pass_held is False and p.pass_margin_s == 5.0


def test_off_stands_before_the_line():
    w = _coming(on=False)
    assert _pick(w) is None and w.job.wait_line == LINE_10
    (note,) = _events(w, "CLEAN_LINE_WAIT")
    assert note.detail == f"line {LINE_10}: Q2 is held by pode1"


def test_it_cleans_first_when_the_transport_is_far_and_leaves_the_node_to_it():
    w = _coming()
    leg = _pick(w)
    assert leg is not None and leg.line == LINE_10 and leg.passing == ("pode1",)
    assert "Q2" not in leg.nodes and w.t.grants.node_holder("Q2") == "pode1"
    assert LINE_10 not in w.job.queue and w.job.wait_line is None and not w.job.gaps
    assert not _events(w, "CLEAN_LINE_WAIT")
    (note,) = _events(w, "CLEAN_PASS_HELD")
    assert note.detail.startswith(f"line {LINE_10} before pode1: ")


def test_the_margin_decides(monkeypatch):
    w = _coming()
    t, m, o = w.t, w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    pts = t._line_leg(m, w.job, LINE_10).points
    spare, _ = t._pass_spare(m, pts, o)
    assert spare > 0
    for margin, goes in ((spare - 0.1, True), (spare + 0.1, False)):
        t.params = replace(t.params, pass_margin_s=margin)
        w.job.wait_line = None
        leg = t._pass_held(m, w.job, LINE_10, t._line_leg(m, w.job, LINE_10), "Q2 is held by pode1")
        assert (leg is not None) is goes


def test_a_transport_near_the_node_is_waited_for():
    x, y = _ready().site.node_pose("Q2")
    w = _coming(at=(x - 0.45, y))
    assert _pick(w) is None and w.job.wait_line == LINE_10 and not _events(w, "CLEAN_PASS_HELD")


def test_an_unknown_eta_is_waited_for(monkeypatch):
    w = _coming()
    monkeypatch.setattr(w.t, "eta_to_point", lambda *a: None)
    assert _pick(w) is None and w.job.wait_line == LINE_10


def test_a_transport_without_a_route_is_waited_for():
    w = _coming()
    w.t._robots["pode1"].route = None
    assert _pick(w) is None and w.job.wait_line == LINE_10


def test_a_transport_standing_on_the_node_is_waited_for():
    w = _coming(at="Q2")
    assert _pick(w) is None and w.job.wait_line == LINE_10


def test_a_docking_transport_is_waited_for():
    w = _coming()
    w.t._robots["pode1"].phase = DOCKING
    assert _pick(w) is None and w.job.wait_line == LINE_10


@pytest.mark.parametrize("node", ["W", "O"])
def test_a_dock_node_is_not_passed(monkeypatch, node):
    """도크 지점(W · O)에 걸리는 줄은 쥔 로봇이 멀어도 먼저 지나가지 않는다."""
    w = _coming()
    t, m = w.t, w.t._robots[CLEANER_NAME]
    line = t._line_leg(m, w.job, LINE_10)
    assert t.grants.force("pode1", [w.site.nodes[node].zone], [node])
    dock = replace(line, nodes=(*line.nodes, node))
    assert t._clean_off_floor(dock)
    assert t._pass_held(m, w.job, LINE_10, line, "Q2 is held by pode1") is not None
    assert t._pass_held(m, w.job, LINE_10, dock, "Q2 is held by pode1") is None
    assert t._pass_held(m, w.job, LINE_10, dock, f"{node} is held by pode1") is None
    # 줄을 고르는 쪽도 도크 지점에 걸리는 줄은 먼저 지나가기를 보지 않는다
    monkeypatch.setattr(t, "_line_leg", lambda m, job, k: dock if k == LINE_10 else None)
    w.job.queue = [LINE_10]
    assert _pick(w) is None and len(_events(w, "CLEAN_PASS_HELD")) == 1


def test_on_the_way_it_goes_on_while_there_is_time():
    w = _coming()
    _send(w)
    for _ in range(5):
        w.step()
    assert not w.events("CLEAN_YIELD") and w.job.leg.kind == LINE


def test_on_the_way_it_stops_and_makes_way_once_the_time_runs_out(monkeypatch):
    w = _coming()
    _send(w)
    goal, eta = w.job.goal_id, w.t.eta_to_point
    left = [None]
    monkeypatch.setattr(w.t, "eta_to_point", lambda *a: eta(*a) if left[0] is None else left[0])
    w.step()
    assert w.job.goal_id == goal
    left[0] = 4.0  # 여유 5 s 아래
    w.step()
    assert w.job.goal_id != goal and LINE_10 in w.job.queue
    assert w.job.leg is None or w.job.leg.kind == YIELD
    said = [*w.events("CLEAN_YIELD"), *w.events("CLEAN_HOME")]
    assert said and "pode1" in said[0].detail and "comes in 4.0 s" in said[0].detail
    assert w.t.grants.node_holder("Q2") == "pode1"


def test_on_the_way_an_unknown_eta_stops_it(monkeypatch):
    w = _coming()
    _send(w)
    goal = w.job.goal_id
    monkeypatch.setattr(w.t, "eta_to_point", lambda *a: None)
    w.step()
    assert w.job.goal_id != goal


def test_the_other_meeting_checks_stay_for_the_passed_transport():
    """먼저 지나가는 중에도 0.3 m 안으로 다가오면 전처럼 비킨다."""
    w = _coming()
    _send(w)
    x, y = w.pos[CLEANER_NAME]
    t = w.t
    t._pass_spare = lambda *a: (math.inf, "")
    for gap in (0.29, 0.27):
        w.pos["pode1"] = (x - gap, y)
        w.step()
    said = [*w.events("CLEAN_YIELD"), *w.events("CLEAN_HOME")]
    assert said and "closes in" in said[0].detail


def test_the_time_out_covers_every_place_the_ways_meet():
    """지점만이 아니라 운반 로봇의 길과 겹치는 자리 모두에서 먼저 빠져야 한다: 남쪽 통로를 마주 가는 줄은 기다린다."""
    w = _coming(k=11)  # (1.863, 0.138)-(1.288, 0.138)
    t, m, o = w.t, w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    pts, q2 = t._line_leg(m, w.job, 11).points, w.site.node_pose("Q2")
    walk = t._pass_walk(m, pts)
    alone = t.eta_to_point("pode1", *q2, 0.18) - t._pass_out_s(walk, q2)
    assert t._pass_spare(m, pts, o)[0] < alone


def test_leaving_a_node_at_the_end_of_the_line_counts_the_way_out():
    w = _coming()
    t, m = w.t, w.t._robots[CLEANER_NAME]
    walk = t._pass_walk(m, [(1.263, 0.238), (1.863, 0.238)])
    q1 = w.site.node_pose("Q1")
    assert math.dist(walk[-1][1], q1) < w.params.clean_reach_m
    assert t._pass_out_s(walk, q1) > walk[-1][0] + math.pi / w.params.nav_turn_rps
    assert t._pass_out_s(walk, (1.4, 0.238)) < walk[-1][0]


@pytest.mark.parametrize("bad", [0.0, -1.0, float("nan")])
def test_a_margin_that_is_not_above_zero_is_refused(bad):
    with pytest.raises(ValueError, match="pass_margin_s"):
        replace(load_params(), pass_margin_s=bad)
