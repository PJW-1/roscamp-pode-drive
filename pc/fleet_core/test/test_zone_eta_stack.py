"""ETA 쌓기(2026-12-06): 출발 보정을 관제 ETA에 잇기, WORK 줄 미리 출발(work_early), 공개 ETA(eta_to_point).

- 출발 보정: eta_depart_s · eta_depart_turn_rps(0이면 끔)를 켜면 서 있는 로봇의 ETA(_eta_left_s)에
  routes.depart_s를 더한다. 서 있음 = 받은 이동이 없거나(goal 없음) base 끝에서 기다림(mo.waiting),
  그리고 남은 첫 조각 시작점 nav_goal_tolerance_m 안. 달리는 로봇과 _left_s(끊김 때 base 끝)는 그대로다.
"""
from __future__ import annotations

from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from fleet_core.traffic.zone import routes
from fleet_core.traffic.zone.routes import ARRIVE, PASS, Route
from zone_harness import Harness

DEPART = {"eta_depart_s": 0.2, "eta_depart_turn_rps": 0.9}


def _standing_at_p3(**changed):
    params = replace(load_params(), **changed)
    w = Harness(layout="v7", starts={"pode1": "P-3", "pode2": "P-1"}, params=params)
    w.report()
    t = w.traffic
    m = t._robots["pode1"]
    route = Route("Q2", t._way(m, "Q2"))
    return w, t, m, route


# ---- 출발 보정 ----
@pytest.mark.parametrize("ending", [PASS, ARRIVE])
def test_off_the_eta_of_a_standing_robot_has_no_departure_time(ending):
    w, t, m, route = _standing_at_p3()
    end = len(route.edges)
    assert t._eta_left_s(m, route, end, ending) == t._left_s(m, route, end, ending)


@pytest.mark.parametrize("ending", [PASS, ARRIVE])
def test_on_a_standing_robot_gets_the_departure_time_added(ending):
    w, t, m, route = _standing_at_p3(**DEPART)
    end = len(route.edges)
    depart = routes.depart_s(w.params, route.edges, m.x, m.y, m.yaw)
    assert depart >= DEPART["eta_depart_s"]
    assert t._eta_left_s(m, route, end, ending) == pytest.approx(
        t._left_s(m, route, end, ending) + depart)


def test_on_a_robot_that_is_driving_gets_no_departure_time():
    w, t, m, route = _standing_at_p3(**DEPART)
    w.call("WORK", "pode1")
    assert w.run_until(lambda: t._robots["pode1"].goal is not None, 5.0), w.log[-10:]
    m = t._robots["pode1"]
    assert m.move_order is not None and not m.move_order.waiting
    w.step()
    end = len(m.route.edges)
    assert t._eta_left_s(m, m.route, end) == t._left_s(m, m.route, end)


def test_on_a_robot_waiting_at_its_base_end_gets_the_departure_time():
    w, t, m, route = _standing_at_p3(**DEPART)
    m.route = route
    route.granted = route.sent = 1
    from fleet_core.traffic.zone.robots import ORDER, Goal, MoveOrder
    m.move_order = MoveOrder("pode1-1", [(1, 0, 1), (2, 1, len(route.edges))], given=1, waiting=True)
    m.goal = Goal("move", 1, 1, route.edges[0].b, ORDER)
    route.done = 1
    m.x, m.y = route.edges[1].points[0]
    end = len(route.edges)
    depart = routes.depart_s(w.params, route.edges[1:], m.x, m.y, m.yaw)
    assert depart > 0.0
    assert t._eta_left_s(m, route, end) == pytest.approx(t._left_s(m, route, end) + depart)
    m.move_order.waiting = False  # 달리는 중이면 더하지 않는다
    assert t._eta_left_s(m, route, end) == t._left_s(m, route, end)


def test_on_the_comm_loss_base_hold_keeps_the_eta_without_departure():
    w, t, m, route = _standing_at_p3(**DEPART)
    end = len(route.edges)
    assert t._left_s(m, route, end) == _standing_at_p3()[1]._left_s(m, route, end)


# ---- WORK 줄 미리 출발(work_early) ----
# 시작 직후 장면: pode1(P-2)이 Q2를 지나 Q1로 가는 동안 pode2(P-3)도 WORK를 받는다.
# 끄면 pode2는 P-3에서 Q2가 풀릴 때까지 서 있다. 켜면 pode2가 Q2에 닿을 ETA가
# pode1이 Q2를 비울 ETA + 여유보다 길 때 Q2 앞 마지막 조각 끝(E-3)까지 먼저 받아 출발한다.
def _both_to_work(**changed):
    params = replace(load_params(), **changed)
    w = Harness(layout="v7", starts={"pode1": "P-2", "pode2": "P-3"}, params=params)
    w.report()
    w.call("WORK", "pode1")
    w.now += 0.05
    w.call("WORK", "pode2")
    return w


def _first_at(w, code, text, robot="pode2"):
    """로그에서 그 로봇 · 사건 · 내용이 처음 나온 시각."""
    for line in w.log:
        head, _, detail = line.partition(": ")
        parts = head.split()
        if parts[1:3] == [robot, code] and text in detail:
            return float(parts[0])
    return None


def _at_q2(w):
    return _first_at(w, "SEGMENT_DONE", "to Q2")


def test_off_the_second_robot_stands_at_its_bay_until_q2_is_free():
    w = _both_to_work()
    w.run(40.0)
    assert "WORK_EARLY" not in w.codes("pode2")
    assert _first_at(w, "DOCK_QUEUED", "waits at P-3") is not None
    assert _at_q2(w) > 20.0
    assert not w.problems


def test_on_the_second_robot_starts_before_q2_is_free_and_gets_there_sooner():
    off = _both_to_work()
    off.run(40.0)
    on = _both_to_work(work_early=True)
    on.run(40.0)
    early = [e.detail for e in on.events if e.robot == "pode2" and e.code == "WORK_EARLY"]
    assert len(early) == 1 and early[0].startswith("starts for Q2 before pode1 frees it")
    # 이 장면에서는 pode1이 사슬 E-2 -> E-3 -> Q2를 다 갈 때까지 E-3을 쥐어 이득이 작다(약 1 s)
    assert _at_q2(on) < _at_q2(off) - 0.5
    assert not on.problems


def test_on_the_early_base_ends_before_q2_and_q2_is_taken_only_when_it_is_free():
    w = _both_to_work(work_early=True)
    t = w.traffic
    assert w.run_until(lambda: "WORK_EARLY" in w.codes("pode2"), 20.0), w.log[-10:]
    assert t.grants.node_holder("Q2") == "pode1"
    m = t._robots["pode2"]
    assert m.route.edges[m.route.granted - 1].b != "Q2"
    assert "Q2" not in [c.target_id for c in w.legs("pode2")]
    w.run(40.0)
    assert _at_q2(w) is not None
    assert not w.problems


def test_a_discarded_early_candidate_leaves_the_grant_waiting_record_as_off():
    """미리 출발 후보를 버리면(조건 안 맞음) grants의 기다림 기록도 끈 판과 같다(_held_up이 읽는다)."""
    off = _both_to_work()
    on = _both_to_work(work_early=True, work_early_margin_s=60.0)
    for _ in range(400):
        off.step()
        on.step()
        assert on.traffic.grants.waiting() == off.traffic.grants.waiting(), on.now
    assert "WORK_EARLY" not in on.codes("pode2")


def _pode1_driving_to_work():
    w = _both_to_work()
    assert w.run_until(lambda: "SEGMENT_DONE" in w.codes("pode1"), 20.0), w.log[-10:]
    w.step()
    return w, w.traffic, w.traffic._robots["pode1"]


def test_the_eta_to_a_node_ahead_is_the_eta_to_the_end_of_the_edge_into_it():
    w, t, m = _pode1_driving_to_work()
    route = m.route
    k = next(i for i in range(route.done, len(route.edges)) if route.edges[i].b == "Q1")
    x, y = w.site.node_pose("Q1")
    # 반지름 0.05에 처음 드는 곳은 Q1 약 0.05 m 앞이다. q_step 끝은 원호라 길을 따른 거리는
    # 곧은 0.05 m보다 조금 길다(꺾는 점 하나 걸침, 0.2 mm 안팎)
    speed = routes.eta_speed(w.params, route.edges[k].mode)
    to_q1 = t._eta_left_s(m, route, k + 1, ARRIVE)
    eta = t.eta_to_point("pode1", x, y, 0.05)
    assert to_q1 - 0.051 / speed < eta <= to_q1 - 0.05 / speed + 1e-9


def test_the_eta_to_a_point_beside_the_route_counts_along_the_edge():
    w, t, m = _pode1_driving_to_work()
    route = m.route
    k = next(i for i in range(route.done, len(route.edges)) if route.edges[i].b == "Q1")
    a, b = route.edges[k].points[3], route.edges[k].points[4]
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2 + 0.02
    eta = t.eta_to_point("pode1", x, y, 0.05)
    assert t._eta_left_s(m, route, k, ARRIVE) < eta < t._eta_left_s(m, route, k + 1, ARRIVE)


def _on_a_straight_edge(along_m):
    """pode1이 (0.2, 0.62)에서 동쪽 1.5 m 곧은 고정 경로 edge 위 along_m 자리를 달린다."""
    from fleet_core.fleet_map import FOLLOW_PATH, Edge
    from fleet_core.traffic.zone.robots import ORDER, Goal
    w = Harness(layout="v7", starts={"pode1": "P-2", "pode2": "P-1"})
    w.report()
    t = w.traffic
    m = t._robots["pode1"]
    a, b = (0.2, 0.62), (1.7, 0.62)
    m.route = Route("M_E", [Edge("", "M_E", FOLLOW_PATH, "", (a, b), ("HALL",), 1.5)])
    m.goal = Goal("move", 1, 1, "M_E", ORDER)
    m.x, m.y = a[0] + along_m, a[1]
    return w, t, routes.eta_speed(w.params, FOLLOW_PATH)


def _two_edges_in_one_piece(along_m):
    """한 조각(seq 1)에 edge 둘 (0, 0.62) -> (1, 0.62) -> (2, 0.62). route.done은 조각이 끝나야
    넘어가므로 로봇이 둘째 edge 위에 있어도 0이다."""
    from fleet_core.fleet_map import FOLLOW_PATH, Edge
    from fleet_core.traffic.zone.robots import ORDER, Goal, MoveOrder
    w = Harness(layout="v7", starts={"pode1": "P-2", "pode2": "P-1"})
    w.report()
    t = w.traffic
    m = t._robots["pode1"]
    a, b, c = (0.0, 0.62), (1.0, 0.62), (2.0, 0.62)
    m.route = Route("M_E", [Edge("", "X", FOLLOW_PATH, "", (a, b), ("HALL",), 1.0),
                            Edge("X", "M_E", FOLLOW_PATH, "", (b, c), ("HALL",), 1.0)],
                    granted=2, sent=2)
    m.move_order = MoveOrder("pode1-1", [(1, 0, 2)], given=1)
    m.goal = Goal("move", 1, 2, "M_E", ORDER)
    m.x, m.y = along_m, 0.62
    return w, t, routes.eta_speed(w.params, FOLLOW_PATH)


def test_a_point_passed_on_an_earlier_edge_of_the_same_piece_has_no_eta():
    w, t, speed = _two_edges_in_one_piece(1.5)
    assert t._robots["pode1"].route.done == 0
    assert t.eta_to_point("pode1", 1.2, 0.62, 0.1) is None


def test_a_point_ahead_on_a_later_edge_of_the_same_piece_is_timed_from_the_robot():
    w, t, speed = _two_edges_in_one_piece(1.5)
    assert t.eta_to_point("pode1", 1.8, 0.62, 0.1) == pytest.approx(0.2 / speed)


def test_the_eta_is_to_the_first_entry_into_the_radius_not_to_the_projection():
    w, t, speed = _on_a_straight_edge(0.0)
    assert t.eta_to_point("pode1", 1.2, 0.62, 0.1) == pytest.approx(0.9 / speed)
    # 옆으로 0.08 m 떨어진 점: 반지름 0.1에 처음 드는 곳은 투영보다 0.06 m 앞
    assert t.eta_to_point("pode1", 1.2, 0.70, 0.1) == pytest.approx(0.94 / speed)


def test_a_point_already_passed_outside_the_radius_has_no_eta():
    w, t, speed = _on_a_straight_edge(1.08)  # 투영(1.0 m)을 지났고 점에서 0.113 m
    assert t.eta_to_point("pode1", 1.2, 0.70, 0.1) is None


def test_the_eta_is_none_off_the_route_or_without_a_route():
    w, t, m = _pode1_driving_to_work()
    assert t.eta_to_point("pode1", 0.285, 0.882, 0.1) is None  # 출고 O: 이 route에 없다
    assert t.eta_to_point("pode2", *w.site.node_pose("Q1"), 0.1) is None  # route 없이 서 있다
    assert t.eta_to_point("nobody", 0.0, 0.0) is None


def test_the_eta_query_does_not_change_the_run():
    plain = _both_to_work()
    plain.run(30.0)
    asked = _both_to_work()
    for _ in range(300):
        asked.step()
        for name in ("pode1", "pode2"):
            asked.traffic.eta_to_point(name, *asked.site.node_pose("Q2"), 0.1)
    assert [(e.robot, e.code, e.detail) for e in asked.events] == [
        (e.robot, e.code, e.detail) for e in plain.events]


def test_on_a_margin_too_large_keeps_the_current_rule():
    """조건이 안 맞으면 끈 것과 사건이 같다(미리 출발 후보는 대기 기록을 남기지 않는다)."""
    off = _both_to_work()
    off.run(40.0)
    w = _both_to_work(work_early=True, work_early_margin_s=60.0)
    w.run(40.0)
    assert "WORK_EARLY" not in w.codes("pode2")
    assert [(e.robot, e.code, e.detail) for e in w.events] == [
        (e.robot, e.code, e.detail) for e in off.events]
