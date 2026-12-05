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
