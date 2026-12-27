"""에이전트 복구와 비상정지(ES-09). 정지 동안 새 명령을 내지 않고, 걸린 움직임을 실패로 세지 않고, 풀리면 룰이 남은 길을 보낸다."""
import math

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.common.commands import CancelCmd, MoveCmd, MoveOrderCmd, RetreatCmd
from fleet_core.traffic.mission import MOVE
from fleet_core.traffic.zone.agent_watch import AGENT_GOAL, ASKING, PLACING
from test_agent_aside import go_aside, moves, two_robots
from test_agent_pair import both, world_of
from test_agent_watch import EXPRESS_BOX, Kind, codes, give, on, start

GOALS = (MoveCmd, MoveOrderCmd, RetreatCmd)
BACK = (C.BACK_UP, {"distance_m": 0.1})


def flush(world):
    for item in world.traffic.take_output():
        world._apply(item)


def stop(world):
    world.traffic.set_estop_hold(True, stop=True)
    flush(world)


def release(world):
    world.traffic.set_estop_hold(False)
    flush(world)


def acting(plan=(BACK,) * 5, world_type=Kind, **kw):
    """상자 앞에서 에이전트가 후진을 시켜 움직이는 중인 pode1."""
    world, _ = start(on(**kw), world_type=world_type)
    advisor = give(world, list(plan))
    world.obstacles.append(EXPRESS_BOX)
    m = world.traffic._robots["pode1"]
    assert world.run_until(lambda: m.goal is not None and m.goal.kind == AGENT_GOAL, 120.0), codes(world)
    return world, advisor, m, world.traffic._agent_book()


def still_for(world, seconds):
    """seconds 동안 나간 이동 · 후진 명령 수."""
    before = len(world.sent(GOALS))
    world.run(seconds)
    return len(world.sent(GOALS)) - before


@pytest.mark.parametrize("fit", [0.0, 0.6])
def test_the_button_takes_the_goal_and_nothing_is_sent_until_it_is_released(fit):
    world, advisor, m, book = acting(agent_pose_fit=fit)
    ep, goal, asked = book.eps["pode1"], m.goal.id, len(advisor.asked)
    stop(world)
    assert m.goal is None and [c.goal_id for c in world.sent(CancelCmd, "pode1")][-1] == goal
    assert still_for(world, 40.0) == 0  # 제자리 3초 · 막힘 보고로 새로 묻지도 않는다
    assert "pode1" not in book.eps and len(advisor.asked) == asked and ep.tries == 0
    assert "AGENT_RETRY" not in codes(world) and not m.health.fault
    world.obstacles.clear()
    release(world)
    assert world.run_until(lambda: any(c.robot == "pode1" for c in world.sent(GOALS)[-1:]) and m.goal is not None, 10.0)
    assert m.goal.kind == MOVE and world.run_until(lambda: "DOCKED" in codes(world), 200.0), codes(world)


def test_a_move_the_robot_ends_with_estop_is_not_a_failed_try():
    """관제가 버튼을 듣기 전에 로봇이 먼저 멈춘 때."""
    world, _, m, book = acting(agent_pose_fit=0.0)
    ep = book.eps["pode1"]
    world.traffic.on_retreat_result("pode1", m.goal.id, False, "ESTOP")
    assert m.goal is None and ep.tries == 0 and "pode1" not in book.eps
    world.step()
    assert "AGENT_RETRY" not in codes(world) and "lost: an emergency stop" in [e.detail for e in world.events if e.code == "AGENT_HANDOFF"]


def test_a_robot_that_only_reports_estop_is_let_go_and_not_taken_again():
    class Pressed(Kind):
        pressed = False

        def _state(self, bot):
            return "ESTOP" if self.pressed and bot.name == "pode1" else super()._state(bot)
    world, advisor, m, book = acting(world_type=Pressed, agent_pose_fit=0.0)
    asked, world.pressed = len(advisor.asked), True
    world.report()
    world.traffic.on_retreat_result("pode1", m.goal.id, False, "CANCELED")  # 사유가 ESTOP이 아니어도 보고로 안다
    assert "pode1" not in book.eps
    world.run(30.0)  # 막음이 없으면 룰은 간격을 두고 길을 다시 보낸다(ES-09). 에이전트는 묻지도 움직이지도 않는다
    assert len(advisor.asked) == asked and "pode1" not in book.eps and codes(world).count("AGENT_TRIGGER") == 1


def test_an_answer_that_comes_after_the_button_moves_nothing():
    world, _ = start(on(), world_type=Kind)
    give(world, [BACK] * 5, latency=3.0)
    world.obstacles.append(EXPRESS_BOX)
    book = world.traffic._agent_book()
    assert world.run_until(lambda: "pode1" in book.eps, 120.0) and book.eps["pode1"].phase == ASKING
    stop(world)
    assert still_for(world, 20.0) == 0 and "AGENT_ACT" not in codes(world) and "pode1" not in book.eps


def test_the_pose_is_looked_at_before_a_moved_robot_is_let_go():
    world, _, m, book = acting(agent_pose_fit=0.6)
    ep = book.eps["pode1"]
    world.feed_local = lambda: None  # 정지 직후에는 새 지도가 아직 없다
    stop(world)
    world.step()
    assert ep.moved and ep.phase == PLACING and book.eps["pode1"] is ep
    del world.feed_local
    assert world.run_until(lambda: "pode1" not in book.eps, 5.0) and not m.health.fault and not ep.moved


@pytest.mark.parametrize("how", ["button", "result"])
def test_when_the_robot_that_moves_aside_is_stopped_both_are_let_go(how):
    world, advisor, book = two_robots([go_aside(), (C.WAIT, {"seconds": 1.0})], agent_pose_fit=0.0)
    m, o = world.traffic._robots["pode1"], world.traffic._robots["pode2"]
    assert world.run_until(lambda: moves(world, "pode2") and o.goal is not None, 10.0)
    ep, goal, asked = book.eps["pode1"], o.goal.id, len(advisor.asked)
    if how == "button":
        stop(world)
    else:
        world.traffic.on_move_result("pode2", goal, False, "ESTOP")
    world.step()
    assert o.goal is None and ep.tries == 0 and "pode1" not in book.eps and "AGENT_RETRY" not in codes(world)
    if how == "button":
        assert still_for(world, 20.0) == 0 and len(advisor.asked) == asked and not m.health.fault and not o.health.fault


@pytest.mark.parametrize("who", ["pode1", "pode2", "button"])
def test_when_one_of_a_pair_is_stopped_the_other_stops_too(who):
    world, _, book = world_of([both(), (None, {})], agent_pose_fit=0.0)
    t = world.traffic
    m, o, ep = t._robots["pode1"], t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: m.goal is not None and o.goal is not None and ep.side is not None and ep.goal_id, 20.0), codes(world)
    goals = {"pode1": ep.goal_id, "pode2": ep.side.goal_id}
    if who == "button":
        stop(world)
    else:
        t.on_move_result(who, goals[who], False, "ESTOP")
    world.step()
    assert m.goal is None and o.goal is None and ep.tries == 0 and "pode1" not in book.eps
    for name, goal in goals.items():
        assert name == who or any(c.goal_id == goal for c in world.sent(CancelCmd, name)), name
    if who == "button":
        assert still_for(world, 20.0) == 0
        at = {n: (b.x, b.y) for n, b in world.bots.items()}
        world.run(2.0)
        assert all(math.dist(at[n], (b.x, b.y)) < 1e-6 for n, b in world.bots.items())


class Pressed(Kind):
    """pressed에 적은 로봇이 상태만 ESTOP으로 보고한다. 걸려 있던 goal의 결과는 오지 않는다."""
    pressed = ""

    def _state(self, bot):
        return "ESTOP" if bot.name == self.pressed else super()._state(bot)


def test_a_robot_that_reports_estop_while_its_result_never_comes_is_let_go():
    world, advisor, m, book = acting(world_type=Pressed, agent_pose_fit=0.0)
    ep, goal, asked, world.pressed = book.eps["pode1"], m.goal.id, len(advisor.asked), "pode1"
    world.step()
    assert m.goal is None and [c.goal_id for c in world.sent(CancelCmd, "pode1")][-1] == goal
    assert ep.tries == 0 and "pode1" not in book.eps and len(advisor.asked) == asked


@pytest.mark.parametrize("who", ["pode1", "pode2"])
def test_when_one_of_a_pair_only_reports_estop_the_other_stops_too(who):
    world, _, book = world_of([both(), (None, {})], agent_pose_fit=0.0)
    m, o, ep = world.traffic._robots["pode1"], world.traffic._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: m.goal is not None and o.goal is not None and ep.side is not None and ep.goal_id, 20.0), codes(world)
    goals, state = {"pode1": ep.goal_id, "pode2": ep.side.goal_id}, world._state
    world._state = lambda bot: "ESTOP" if bot.name == who else state(bot)
    world.step()
    assert m.goal is None and o.goal is None and ep.tries == 0 and "pode1" not in book.eps
    assert all(any(c.goal_id == goal for c in world.sent(CancelCmd, name)) for name, goal in goals.items())
