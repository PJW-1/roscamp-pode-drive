"""물러난 뒤의 위치 확인(plan_fail_backup_m + agent_pose_fit, 에이전트는 끔): 틀린 자세로 원래 길을 다시 보내지 않는다."""
import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import CancelCmd, MoveCmd, MoveOrderCmd, RetreatCmd, SetPoseCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.mission import POSE_LOST
from test_agent_place import Lost, apart

NAME = "pode1"
ROUTE = (MoveCmd, MoveOrderCmd)


def going(**params):
    """pode1이 넓은 구역에서 길을 찾아 달리는 중. 뒤로 10 cm를 가도 쥔 구역 안이다."""
    p = replace(load_params(), plan_fail_backup_m=0.10, agent_sync=True, **params)
    world = Lost(starts={NAME: "P-1", "pode2": "P-2", "pode3": "P-3"}, params=p)
    world.report()
    world.call("WORK", NAME)
    m = world.traffic._robots[NAME]
    assert world.run_until(lambda: m.goal is not None and world.traffic._mode(m) == "nav_goal" and world.now > 1.0, 20.0)
    bot = world.bots[NAME]
    bot.yaw, bot.y = math.pi / 2, max(bot.y, 0.30)
    world.report()
    return world, m, bot


def abort(world, m, bot):
    """로봇이 지금 goal을 NAV_ABORTED로 끝낸다. 지금까지 나간 길의 수를 돌려준다."""
    goal = m.goal.id
    bot.cmd, bot.run, bot.points = None, None, []
    mark = len(world.sent(ROUTE, NAME))
    world.traffic.on_move_result(NAME, goal, False, "NAV_ABORTED")
    world.step()
    return mark


def no_new_map(world):
    """이제부터 local costmap이 오지 않는다(위치 확인이 기다린다). 돌려준 것을 부르면 다시 온다."""
    world.feed_local = lambda: None
    return lambda: world.__dict__.pop("feed_local")


def routes(world, mark) -> int:
    return len(world.sent(ROUTE, NAME)) - mark


def test_a_right_pose_sends_the_route_after_the_back_up():
    world, m, bot = going()
    mark, y = abort(world, m, bot), bot.y
    assert world.run_until(lambda: routes(world, mark), 15.0)
    assert bot.y == pytest.approx(y - 0.10, abs=0.02) and m.attempts == 1
    assert not world.sent(SetPoseCmd) and not world.traffic._agent_holds(m)
    assert "AGENT_TRIGGER" not in world.codes(NAME)


def test_a_wrong_pose_is_corrected_before_the_route_goes_out():
    world, m, bot = going()
    mark = abort(world, m, bot)
    world.slip(NAME, 0.06, 0.03, 45.0)
    assert world.run_until(lambda: world.sent(SetPoseCmd, NAME), 15.0)
    assert not routes(world, mark), "no route with the wrong pose"
    assert world.run_until(lambda: routes(world, mark), 10.0)
    far, turn = apart(world.told(bot), world.true(bot))
    assert far < 0.02 and turn < 2.0 and m.attempts == 1


def test_a_pose_that_cannot_be_found_ends_isolated_within_the_old_limit(monkeypatch):
    from fleet_core.agent_recovery import pose_fit
    monkeypatch.setattr(pose_fit, "search", lambda near, walls: (near.pose, 0.0))
    world, m, bot = going()
    mark = abort(world, m, bot)
    world.slip(NAME, 0.06, 0.03, 45.0)
    assert world.run_until(lambda: m.health.fault, 60.0)
    assert m.health.fault_reason == POSE_LOST and m.health.pose_doubt and not routes(world, mark)
    assert m.attempts == world.params.move_retry_limit + 1
    assert len(world.sent(RetreatCmd, NAME)) <= world.params.move_retry_limit, "it backs once per counted failure"
    assert not world.traffic._agent_holds(m)


def test_a_robot_that_moved_without_a_map_gets_no_route():
    world, m, bot = going()
    mark = abort(world, m, bot)
    world.feed_local = lambda: None
    assert world.run_until(lambda: m.health.fault, 60.0)
    assert m.health.fault_reason == POSE_LOST and not routes(world, mark)


def test_a_robot_that_could_not_back_and_has_no_map_follows_the_old_rule():
    world, m, bot = going()
    world.feed_local = lambda: None
    world.run(2.0)
    bot.y, bot.x = 0.02, 0.15  # 10 cm 뒤는 경기장 밖
    world.report()
    mark = abort(world, m, bot)
    assert world.run_until(lambda: routes(world, mark), 15.0)
    assert not world.sent(RetreatCmd, NAME) and m.attempts == 1


def test_a_robot_that_could_not_back_is_checked_too():
    world, m, bot = going()
    bot.y, bot.x = 0.02, 0.15
    world.slip(NAME, 0.0, 0.0, 45.0)
    world.report()
    mark = abort(world, m, bot)
    assert not world.sent(RetreatCmd, NAME)
    assert world.run_until(lambda: routes(world, mark) or m.health.fault, 30.0)
    assert m.health.fault_reason == POSE_LOST or apart(world.told(bot), world.true(bot))[1] < 2.0


def test_zero_fit_sends_the_route_without_looking():
    world, m, bot = going(agent_pose_fit=0.0)
    mark = abort(world, m, bot)
    world.slip(NAME, 0.06, 0.03, 45.0)
    assert world.run_until(lambda: routes(world, mark), 15.0)
    assert not world.sent(SetPoseCmd) and not world.params.watches_pose


def test_nothing_else_sends_the_robot_away_while_it_is_checked():
    world, m, bot = going()
    abort(world, m, bot)
    no_new_map(world)
    assert world.run_until(lambda: m.goal is None, 10.0)
    assert world.traffic._agent_holds(m) and world.traffic._agent_quiet(m)
    assert not world.traffic._to_parking(m, "INFO", "HALL_YIELD", "goes to")


def test_a_lost_back_up_is_looked_at_only_after_the_robot_must_have_stopped():
    world, m, bot = going()
    mark = abort(world, m, bot)
    world.traffic.on_goal_lost(NAME, m.goal.id)
    ends = world.now + 0.10 / world.params.retreat_speed_mps * 2.0 + 2.0  # 로봇의 후진 시한(retreat.py)
    assert world.run_until(lambda: routes(world, mark), 40.0)
    assert world.now > ends and world.sent(CancelCmd, NAME)


def test_a_stop_during_the_back_up_still_checks_the_pose():
    world, m, bot = going()
    mark = abort(world, m, bot)
    world.slip(NAME, 0.06, 0.03, 45.0)
    world.traffic.on_run_mode("STOP")
    world.run(10.0)
    assert not world.traffic._agent_holds(m) and not routes(world, mark)
    fixed = apart(world.told(bot), world.true(bot))[0] < 0.02
    assert fixed or m.health.fault_reason == POSE_LOST


def test_a_robot_silent_during_the_check_is_checked_again_when_it_is_back():
    world, m, bot = going()
    mark = abort(world, m, bot)
    back_on = no_new_map(world)
    assert world.run_until(lambda: m.goal is None, 10.0)
    world.silent.add(NAME)
    back_on()
    world.run(8.0)
    assert m.health.comm and world.traffic._agent_holds(m) and not routes(world, mark)
    world.slip(NAME, 0.06, 0.03, 45.0)
    world.silent.clear()
    assert world.run_until(lambda: routes(world, mark), 30.0)
    assert apart(world.told(bot), world.true(bot))[0] < 0.02


def test_a_robot_that_fails_for_another_reason_keeps_it():
    world, m, bot = going()
    abort(world, m, bot)
    world.traffic._fail(m, "ROBOT_ERROR")
    world.run(1.0)
    assert m.health.fault_reason == "ROBOT_ERROR" and m.health.pose_doubt
    assert not world.traffic._agent_holds(m)


# ---- 로봇이 멈춘 것을 알 때까지 ----

def still_s(world) -> float:
    """물러나는 로봇의 제 시한(retreat.py: 거리/속도의 두 배 + 2 s)."""
    return 0.10 / world.params.retreat_speed_mps * 2.0 + 2.0


def test_a_back_up_whose_result_never_comes_does_not_hold_the_robot_for_ever():
    world, m, bot = going()
    mark = abort(world, m, bot)
    began, world.hold_answers = world.now, True
    bot.cmd, bot.points = None, []  # 멈췄지만 결과가 오지 않는다
    assert world.run_until(lambda: routes(world, mark), 40.0)
    assert world.now > began + still_s(world) and world.sent(CancelCmd, NAME)


def test_a_refused_second_back_up_does_not_forget_that_the_first_one_moved_it():
    world, m, bot = going()
    mark = abort(world, m, bot)
    no_new_map(world)
    assert world.run_until(lambda: len(world.sent(RetreatCmd, NAME)) == 2, 20.0)
    bot.cmd, bot.points = None, []
    world.traffic.on_goal_rejected(NAME, m.goal.id)
    world.run(12.0)
    assert not routes(world, mark)
    assert m.health.fault_reason == POSE_LOST


def test_after_a_stop_the_pose_is_looked_at_only_once_the_robot_must_stand():
    world, m, bot = going()
    abort(world, m, bot)
    began = world.now
    world.traffic.on_run_mode("STOP")
    world.run(still_s(world) - 1.0)
    assert world.traffic._agent_holds(m), "the cancel may not have reached it yet"
    assert world.run_until(lambda: not world.traffic._agent_holds(m), 10.0) and world.now > began + still_s(world)


def test_a_short_silence_does_not_bring_the_look_forward():
    world, m, bot = going()
    mark = abort(world, m, bot)
    ends = world.now + still_s(world)
    world.traffic.on_goal_lost(NAME, m.goal.id)
    world.silent.add(NAME)
    assert world.run_until(lambda: m.health.comm, 10.0)
    world.silent.clear()
    world.slip(NAME, 0.06, 0.03, 45.0)
    sent = len(world.sent(RetreatCmd, NAME))
    while world.now < ends:
        world.step()
        assert not routes(world, mark) and len(world.sent(RetreatCmd, NAME)) == sent and not world.sent(SetPoseCmd)
