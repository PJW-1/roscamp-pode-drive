"""에이전트 복구(agent_recovery)와 직원통로로만 출고(outbound_express)를 함께 켰을 때.

에이전트가 맡은 로봇은 원래 길의 허락을 쥔 채 물러나거나 서 있다. 뒤 로봇이 그 로봇을 "통로를 지나가는 중"으로 보고
급행에 따라 들어가면 물러나는 로봇과 마주친다. 맡은 동안은 뒤따르지 않고 W에서 기다린다.
"""
from fleet_core.agent_recovery import contract as C
from fleet_core.common.commands import MoveOrderCmd
from fleet_core.traffic.zone.agent_watch import ACTING
from test_agent_watch import Facing, give, on

BOX = (0.60, 0.89, 0.15)  # 앞 로봇이 출고 도크까지 허락받은 뒤에 막히는 자리


def express_end(world) -> list:
    """pode1이 급행 끝자리로 가는 order를 받은 적이 있나."""
    return [c for c in world.commands if isinstance(c, MoveOrderCmd) and c.robot == "pode1"
            and any(s.end_node == "O_X" for s in c.base)]


def held_ahead(plan):
    """pode2가 급행에서 상자에 막혀 에이전트가 움직이는 동안 pode1이 W에서 출고로 나가려 한다."""
    world = Facing(layout="v7", params=on(outbound_express=True), dock_front=True,
                   starts={"pode1": "W", "pode2": "W_X"})
    give(world, plan)
    world.report()
    world.obstacles.append(BOX)
    world.call("WORK", "pode1")  # W에 서서 싣는다
    world.call("OUTBOUND", "pode2")
    book = world.traffic._agent_book()
    m = world.traffic._robots["pode2"]
    assert world.run_until(lambda: "pode2" in book.eps and book.eps["pode2"].phase == ACTING and m.goal is not None,
                           60.0), "\n".join(world.log[-20:])
    return world, book


def test_a_robot_behind_does_not_follow_one_the_agent_is_backing_up():
    world, book = held_ahead([(C.BACK_UP, {"distance_m": 0.1})] * 3)
    world.call("OUTBOUND", "pode1")
    while "pode2" in book.eps and world.now < 90.0:
        world.step()
        assert not express_end(world), f"{world.now:.1f} s: follows a robot the agent holds"
        assert world.traffic.grants.claimed_by("pode1") == ()
    assert world.problems == []
