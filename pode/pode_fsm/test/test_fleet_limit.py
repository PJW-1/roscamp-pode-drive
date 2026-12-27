"""관제 속도 상한(fleet_speed_limit): 같은 주문이 달리는 동안, 받은 지 3 s 안에서만 듣고 자기 제한과 합쳐 더 낮은 값을 보낸다(ROS 없음)."""
import math

import pytest
from pode_fsm.backup import BackUp
from pode_fsm.core import FsmParams, LimitSpeed, SendPath
from pode_fsm.nav_goal import SendNavGoal
from pode_fsm.order_fsm import FLEET_LIMIT_HOLD_S
from pode_fsm.order_queue import MODE_RETREAT
from test_order import (
    DRIVING,
    HERE,
    S1,
    S2,
    STILL,
    THROUGH,
    goal_seg,
    line,
    no_obstacle,
    of,
    order,
    ready,
)

FAR = goal_seg(1, 1.8, 0.3)
CAP = FsmParams().horizon_cap_mps


def tick(fsm, t, pose=HERE, speed=DRIVING):
    fsm.heartbeat(t)
    return [c.mps for c in fsm.tick(t, pose, speed, no_obstacle) if isinstance(c, LimitSpeed)]


def on_nav_goal(oid="o1"):
    fsm = ready()
    assert of(order(fsm, "g1", 0.1, [FAR], oid=oid), SendNavGoal)
    assert tick(fsm, 0.2) == []  # 처음 0은 ready()의 tick이 보냈다
    return fsm


def test_the_limit_of_the_running_order_goes_to_nav2_once():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.07, 1.0)
    assert tick(fsm, 1.0) == [0.07]
    fsm.fleet_speed_limit("o1", 0.07, 2.0)
    assert tick(fsm, 2.0) == []


def test_it_works_on_a_fixed_path_too():
    fsm = ready()
    assert of(order(fsm, "g1", 0.1, [S1]), SendPath)
    fsm.fleet_speed_limit("o1", 0.07, 0.2)
    assert tick(fsm, 0.2) == [0.07]


def test_zero_releases_at_the_next_tick():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.07, 1.0)
    tick(fsm, 1.0)
    fsm.fleet_speed_limit("o1", 0.0, 1.1)
    assert tick(fsm, 1.1) == [0.0]


@pytest.mark.parametrize("bad", [math.nan, math.inf, -0.05])
def test_a_senseless_value_is_no_limit(bad):
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", bad, 1.0)
    assert tick(fsm, 1.0) == []


def test_a_limit_above_the_robots_own_speed_never_speeds_it_up():
    """RPP는 speed_limit을 순항 속도로 쓰므로 제 속도보다 큰 상한은 제 속도로 낮춰 보낸다."""
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", CAP + 0.05, 1.0)
    assert tick(fsm, 1.0) == [CAP]


def test_a_limit_for_another_order_is_ignored():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o0", 0.07, 1.0)
    assert tick(fsm, 1.0) == []
    fsm.fleet_speed_limit("o1", 0.07, 1.1)
    fsm.fleet_speed_limit("o0", 0.0, 1.2)
    assert tick(fsm, 1.2) == [0.07]


def test_after_three_silent_seconds_the_robot_returns_to_its_speed_by_itself():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.07, 1.0)
    assert tick(fsm, 1.0) == [0.07]
    assert tick(fsm, 1.0 + FLEET_LIMIT_HOLD_S - 0.05) == []
    assert tick(fsm, 1.0 + FLEET_LIMIT_HOLD_S) == [0.0]
    fsm.fleet_speed_limit("o1", 0.08, 5.0)
    assert tick(fsm, 5.0) == [0.08]


def through_end(fleet):
    """잠금 경계에서 끝나는 경로의 끝 5 cm 앞: 자기 제한도 걸린다."""
    fsm = ready()
    order(fsm, "g1", 0.1, [line(1, 0.3, 0.8, ctrl=THROUGH)], [line(2, 0.8, 1.3)])
    near = (0.75, 0.3, 0.0)
    if fleet:
        fsm.fleet_speed_limit("o1", fleet, 0.2)
    return tick(fsm, 0.2, near)


def test_the_lower_of_the_two_limits_wins_both_ways():
    [own] = through_end(None)
    assert 0.0 < own < CAP
    assert through_end(round(own + 0.01, 3)) == [own]
    assert through_end(round(own - 0.01, 3)) == [round(own - 0.01, 3)]


def test_an_expired_fleet_limit_leaves_the_robots_own_limit():
    fsm = ready()
    order(fsm, "g1", 0.1, [line(1, 0.3, 0.8, ctrl=THROUGH)], [line(2, 0.8, 1.3)])
    near = (0.75, 0.3, 0.0)
    [own] = through_end(None)
    fsm.fleet_speed_limit("o1", own - 0.01, 0.2)
    tick(fsm, 0.2, near)
    assert tick(fsm, 0.2 + FLEET_LIMIT_HOLD_S, near) == [own]


def test_an_order_update_keeps_the_limit():
    fsm = ready()
    order(fsm, "g1", 0.1, [S1], [S2])
    fsm.fleet_speed_limit("o1", 0.07, 0.2)
    assert tick(fsm, 0.2) == [0.07]
    order(fsm, "g2", 0.3, [S2], update=1, stitch="N1")
    assert fsm.is_running("g2")
    assert tick(fsm, 0.4) == []
    fsm.fleet_speed_limit("o1", 0.08, 0.5)
    assert tick(fsm, 0.5) == [0.08]


@pytest.mark.parametrize("oid", ["o2", "o1"])
def test_a_new_order_starts_without_the_limit(oid):
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.07, 1.0)
    tick(fsm, 1.0)
    order(fsm, "g2", 1.1, [FAR], oid=oid)
    assert tick(fsm, 1.2) == [0.0]


def test_the_end_of_the_order_releases_the_limit():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.07, 1.0)
    tick(fsm, 1.0)
    fsm.cancel("g1", 1.1)
    assert tick(fsm, 1.2) == [0.0]
    fsm.fleet_speed_limit("o1", 0.07, 1.3)  # 늦게 온 것도 듣지 않는다
    assert tick(fsm, 1.3) == []


def test_a_retreat_in_an_order_is_not_slowed():
    fsm = ready()
    back = line(1, 0.3, 0.1, mode=MODE_RETREAT)
    out = order(fsm, "g1", 0.1, [back])
    [send] = of(out, SendPath)
    assert send.reverse
    fsm.fleet_speed_limit("o1", 0.03, 0.2)
    assert tick(fsm, 0.2) == []


def test_a_retreat_goal_after_the_order_is_not_slowed():
    fsm = on_nav_goal()
    fsm.fleet_speed_limit("o1", 0.03, 1.0)
    tick(fsm, 1.0)
    fsm.retreat("r1", 1.1, 0.2, 0.05, [HERE, (0.1, 0.3, 0.0)], HERE)
    assert tick(fsm, 1.2, speed=STILL) == [0.0]


def test_the_back_up_of_the_self_recovery_is_not_slowed():
    fsm = ready(local_yield=False)
    there = (0.6, 0.3, 0.0)  # 물러날 지나온 길이 있다
    order(fsm, "g1", 0.1, [S1])
    fsm.fleet_speed_limit("o1", 0.03, 0.2)
    assert tick(fsm, 0.2, there) == [0.03]
    fsm.heartbeat(0.3)
    [back] = of(fsm.nav_result(fsm._active.seq, "aborted", 0.3, there, no_obstacle), BackUp)
    assert tick(fsm, 0.4, there) == [0.0]
    fsm.backup_result(back.seq, "succeeded", 0.5, (0.5, 0.3, 0.0))
    assert tick(fsm, 0.6, (0.5, 0.3, 0.0)) == [0.03]
