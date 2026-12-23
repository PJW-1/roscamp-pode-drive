"""길 찾기 실패 뒤 물러나기(plan_fail_backup_m, 기본 끔): 룰이 실패를 센 뒤, 다시 보내기 전에 곧게 물러난다.

여기서는 위치 확인을 끄고(agent_pose_fit 0) 움직임과 셈만 본다. 확인은 test_zone_plan_backup_pose.py."""
import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import CancelCmd, MoveOrderCmd, RetreatCmd
from fleet_core.common.params import load_params
from test_zone_block_marks import Seeing

NAME = "pode1"


def start(backup=0.10):
    """pode1이 넓은 구역(HALL)에서 길을 찾아 달리는 중."""
    world = Seeing(starts={NAME: "P-1", "pode2": "P-2", "pode3": "P-3"},
                   params=replace(load_params(), plan_fail_backup_m=backup, agent_pose_fit=0.0))
    world.report()
    world.call("WORK", NAME)
    m = world.traffic._robots[NAME]
    assert world.run_until(lambda: m.goal is not None and world.traffic._mode(m) == "nav_goal"
                           and world.now > 1.0, 20.0)
    m.yaw = math.pi / 2  # 뒤로 10 cm를 가도 쥔 구역 안
    m.y = max(m.y, 0.30)
    world.traffic.take_output()
    return world, m


def fail(world, m, reason="NAV_ABORTED"):
    """로봇이 지금 goal을 reason으로 끝냈다. 관제가 그 자리에서 낸 것."""
    world.traffic.on_move_result(NAME, m.goal.id, False, reason)
    return world.traffic.take_output()


def of(out, kind):
    return [c for c in out if isinstance(c, kind)]


def codes(out):
    return [c.code for c in out if hasattr(c, "code")]


def test_off_is_the_shipped_default_and_changes_nothing():
    assert load_params().plan_fail_backup_m == 0
    world, m = start(backup=0.0)
    out = fail(world, m)
    assert not of(out, RetreatCmd) and m.goal is None and m.attempts == 1
    assert codes(out) == ["GOAL_RETRY"]


def test_a_plan_failure_is_counted_and_then_backs_straight():
    world, m = start()
    out = fail(world, m)
    (back,) = of(out, RetreatCmd)
    # 길 없이 거리만 보낸다: 로봇의 Nav2 BackUp이 뒤를 보며 간다
    assert (back.distance_m, back.speed_mps, back.path) == (0.10, world.params.retreat_speed_mps, ())
    assert m.attempts == 1 and codes(out) == ["GOAL_RETRY", "PLAN_BACKUP"]


def test_the_same_route_is_sent_at_once_after_the_back_up():
    world, m = start()
    route = m.route
    (back,) = of(fail(world, m), RetreatCmd)
    world.traffic.step(NAME)
    assert not of(world.traffic.take_output(), MoveOrderCmd), "nothing is sent while it backs"
    world.traffic.on_retreat_result(NAME, back.goal_id, True)
    world.traffic.step(NAME)
    out = world.traffic.take_output()
    assert len(of(out, MoveOrderCmd)) == 1 and m.route is route
    assert "PLAN_BACKUP_DONE" in codes(out) and m.attempts == 1


@pytest.mark.parametrize("how", ["behind", "rejected", "not_sent"])
def test_a_back_up_that_cannot_run_leaves_the_old_rule(how):
    world, m = start()
    (back,) = of(fail(world, m), RetreatCmd)
    traffic = world.traffic
    world.now += 3.0  # 처음 실패 때 잡은 기다림이 지난 뒤에 못 물러남
    if how == "behind":
        traffic.on_retreat_result(NAME, back.goal_id, False, "OBSTACLE_BEHIND")
    elif how == "rejected":
        traffic.on_goal_rejected(NAME, back.goal_id)
    else:
        traffic.on_goal_not_sent(NAME, back.goal_id)
    assert m.goal is None and m.attempts == 1, "the failure is counted once"
    assert m.retry_at == pytest.approx(world.now + world.params.move_retry_wait_s), "waits as before"
    assert codes(traffic.take_output()) == ["PLAN_BACKUP_FAILED"]
    traffic.step(NAME)
    assert not of(traffic.take_output(), MoveOrderCmd)


def test_a_lost_back_up_is_canceled_on_the_robot():
    world, m = start()
    (back,) = of(fail(world, m), RetreatCmd)
    world.traffic.on_goal_lost(NAME, back.goal_id)
    out = world.traffic.take_output()
    assert [c.goal_id for c in of(out, CancelCmd)] == [back.goal_id]
    assert m.goal is None and m.result_lost_at is None and m.attempts == 1
    # 취소가 닿지 않아도 로봇의 후진은 제 시한(거리/속도의 두 배 + 2 s)에 끝난다. 그 전에는 새 명령을 내지 않는다
    assert m.retry_at >= world.now + 0.10 / world.params.retreat_speed_mps * 2 + 2.0


def test_the_limit_is_the_old_one():
    """세 번째 실패에서 격리된다: 물러나기가 시도 수를 늘리지 않는다."""
    world, m = start()
    for n in (1, 2):
        (back,) = of(fail(world, m), RetreatCmd)
        world.traffic.on_retreat_result(NAME, back.goal_id, True)
        world.traffic.step(NAME)
        world.traffic.take_output()
        assert m.attempts == n and m.goal is not None
    out = fail(world, m)
    assert not of(out, RetreatCmd) and "ROBOT_ISOLATED" in codes(out)


@pytest.mark.parametrize("reason", ["OBSTACLE_BEHIND", "TIMEOUT", "NAV_UNAVAILABLE", "PATH_NOT_CONNECTED"])
def test_other_failures_do_not_back(reason):
    world, m = start()
    assert not of(fail(world, m, reason), RetreatCmd)


def test_a_fixed_path_leg_does_not_back():
    """고정 경로에서는 길을 찾지 않는다."""
    world, m = start()
    assert world.run_until(lambda: world.traffic._mode(m) == "follow_path", 60.0)
    world.traffic.take_output()
    assert not of(fail(world, m), RetreatCmd)


def test_it_does_not_back_out_of_the_zones_it_holds():
    world, m = start()
    m.x, m.y, m.yaw = 0.15, 0.02, math.pi / 2  # 10 cm 뒤는 경기장 밖
    out = fail(world, m)
    assert not of(out, RetreatCmd) and m.goal is None and m.attempts == 1


@pytest.mark.parametrize("bar", ["PAUSE", "manual_hold", "mode_wait"])
def test_nothing_moves_while_the_fleet_sends_no_goals(bar):
    world, m = start()
    if bar == "PAUSE":
        world.traffic.on_run_mode("PAUSE")
    else:
        getattr(world.traffic, f"set_{bar}")(NAME, True)
    world.traffic.take_output()
    assert not of(fail(world, m), RetreatCmd)


def test_a_robot_that_went_silent_is_not_backed():
    """오래된 자리와 방향으로 뒤를 정하지 않는다."""
    world, m = start()
    m.health.comm = "COMM_LOST"
    assert not of(fail(world, m), RetreatCmd)


def test_stop_cancels_a_back_up_that_runs():
    world, m = start()
    (back,) = of(fail(world, m), RetreatCmd)
    world.traffic.on_run_mode("STOP")
    out = world.traffic.take_output()
    assert back.goal_id in [c.goal_id for c in of(out, CancelCmd)] and m.goal is None


@pytest.mark.parametrize("bad", [-0.1, 0.02, 0.2, True, float("nan")])
def test_the_distance_is_checked(bad):
    with pytest.raises(ValueError, match="plan_fail_backup_m"):
        replace(load_params(), plan_fail_backup_m=bad)
