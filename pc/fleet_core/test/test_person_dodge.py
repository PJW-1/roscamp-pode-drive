"""로봇이 사람을 스스로 피하는 동안(RECOVERING + local_yield)의 관제: 격리하지 않고, 예약을 두며, 끝나면 이어 간다.

로봇은 관제 goal을 쥔 채 온 길로 물러났다가 돌아온다(예약한 자리 밖일 수 있다). 피할 곳이 없으면 사람 앞 BLOCKED를
보고하고 관제가 다른 길을 찾는다. 청소 줄의 같은 보고는 test_zone_cleaning.test_local_yield_is_not_counted 가 본다.
"""
import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import CancelCmd, RobotIsolated
from fleet_core.common.params import load_params
from test_zone_block_marks import Seeing

DODGE_S = 60.0  # 사람이 한참 비키지 않은 셈: 관제의 막힘 · 자가 복구 · 멈춤 시한보다 길다


class Dodging(Seeing):
    """dodge 이면 pode1 이 말한 단계를 보고하며 온 길로 back_m 까지 물러나 선다. 아니면 하던 대로."""
    dodge, said, back_m = False, ("RECOVERING", "backup"), 0.30

    def __init__(self, **kw):
        self.trail, self.gone = [], 0.0
        super().__init__(**kw)

    def _move(self, bot):
        if bot.name != "pode1" or not self.dodge:
            if bot.name == "pode1":
                self.trail.append((bot.x, bot.y))
            super()._move(bot)
            return
        while self.trail and self.gone < self.back_m and self.said[0] == "RECOVERING":
            x, y = self.trail.pop()
            step = math.dist((x, y), (bot.x, bot.y))
            bot.x, bot.y = x, y
            self.gone += step
            if step > 1e-6:
                break

    def report(self):
        for bot in self.bots.values():
            mine = bot.name == "pode1" and self.dodge
            state, step = self.said if mine else (self._state(bot), "")
            ahead = (bot.x + 0.2 * math.cos(bot.yaw), bot.y + 0.2 * math.sin(bot.yaw), "person")
            self.traffic.on_robot_state(bot.name, bot.x, bot.y, bot.yaw, state, local_yield=step,
                                        obstacle=ahead if state == "BLOCKED" else None)


def back_beside_o_in(takes, before=None):
    """O 에서 나온 로봇이 O_IN 곁(7 cm)까지 물러나 선다. before 는 물러나기 전에 할 일."""
    world = on_the_way(replace(load_params(), yield_takes_nodes=takes), True, 0.45)
    if before:
        before(world)
    world.back_m, world.dodge = 0.45, True
    world.run(20.0)
    here = world.bots["pode1"]
    assert math.dist((here.x, here.y), world.site.node_pose("O_IN")) < 0.10
    return world


def test_the_place_it_dodges_to_is_held_and_given_back():
    held = lambda w: set(w.traffic.grants.nodes_of("pode1"))  # noqa: E731
    assert "O_IN" not in held(back_beside_o_in(False))  # 끄면 지금과 같다
    world = back_beside_o_in(True)
    assert "O_IN" in held(world)
    assert [e.detail for e in world.events if e.code == "LOCAL_YIELD" and "O_IN" in e.detail] == ["holds O_IN where it stands"]
    world.dodge = False
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION", 90.0)
    assert "O_IN" not in held(world)


def yielding_at(x, y, zones=("HALL",)):
    """pode1 이 zones 만 쥔 채 (x, y) 에 서서 비키는 중이라고 한 번 보고한 세계."""
    world = Dodging(layout="v7", starts={"pode1": "P-1", "pode2": "P-2"}, params=replace(load_params(), yield_takes_nodes=True))
    world.step()
    grants = world.traffic.grants
    for zone in grants.held_by("pode1"):
        grants.release_zone("pode1", zone)
    for node in grants.nodes_of("pode1"):
        grants.release_node("pode1", node)
    assert grants.force("pode1", list(zones), [])
    bot = world.bots["pode1"]
    bot.x, bot.y, world.dodge, world.said, world.trail = x, y, True, ("RECOVERING", "wait"), []
    world.step()
    return world


def test_a_node_of_the_next_zone_is_held_too():
    world = yielding_at(0.49, 0.882)  # 홀에 섰지만 급행의 O_X 에서 17 cm
    assert world.site.zone_at(0.49, 0.882) == "HALL" and world.site.nodes["O_X"].zone != "HALL"
    assert "O_X" in world.traffic.grants.nodes_of("pode1")


def test_a_node_taken_outside_its_zones_is_given_back():
    world = yielding_at(*yielding_at(0.49, 0.882).site.node_pose("GAP_S")[:2], zones=())
    grants, bot = world.traffic.grants, world.bots["pode1"]
    assert "GAP_S" in grants.nodes_of("pode1") and "HALL" in grants.held_by("pode1")  # 구역도 쥐어야 놓기가 돈다
    world.dodge = False
    bot.x -= 0.35
    world.run(2.0)
    assert "GAP_S" not in grants.nodes_of("pode1")


def test_a_place_another_robot_holds_is_only_reported():
    def taken(world):
        assert world.traffic.grants.force("pode2", [], ["O_IN"])
        world.traffic._release_behind = lambda m, keep_route=True: []  # pode2 가 쥔 채로 둔다
    world = back_beside_o_in(True, taken)
    assert "O_IN" not in world.traffic.grants.nodes_of("pode1") and "O_IN" in world.traffic.grants.nodes_of("pode2")
    assert [e.detail for e in world.events if "O_IN" in e.detail and e.code == "LOCAL_YIELD"] == ["stands on O_IN, which pode2 holds"]


def on_the_way(params, order, share):
    """v7 에서 pode1 이 O 도크에서 W 까지 가는 길의 share 만큼 갔을 때."""
    world = Dodging(layout="v7", starts={"pode1": "O", "pode2": "P-2"}, params=replace(params, use_order_model=order))
    world.step()
    world.call("WORK", "pode1")
    far = math.dist(*(world.site.node_pose(n) for n in ("O", "W")))
    here = world.bots["pode1"]
    assert world.run_until(lambda: math.dist((here.x, here.y), world.site.node_pose("O")) > share * far, 60.0)
    return world


@pytest.mark.parametrize("order", [False, True])
@pytest.mark.parametrize("share", [0.45, 0.7])
def test_a_long_dodge_keeps_the_goal_and_the_reservation_and_then_goes_on(order, share):
    world = on_the_way(load_params(), order, share)
    goal, held = world.view("pode1")["goal_id"], set(world.traffic.grants.held_by("pode1"))
    cancels = len(world.sent(CancelCmd, "pode1"))
    world.dodge = True
    world.run(DODGE_S / 2)
    world.said = ("RECOVERING", "wait")
    world.run(DODGE_S / 2)
    assert world.gone > 0.25
    assert world.view("pode1")["goal_id"] == goal and len(world.sent(CancelCmd, "pode1")) == cancels
    assert held <= set(world.traffic.grants.held_by("pode1"))
    assert not {"GOAL_FAILED", "GOAL_STALLED", "ZONE_MARKED_BLOCKED"} & set(world.codes("pode1"))
    here = world.bots["pode1"]
    assert min(world.site.distance_to_zone(here.x, here.y, z) for z in world.traffic.grants.held_by("pode1")) <= 0.05
    world.dodge = False
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION", 90.0)
    assert not [c for c in world.commands if isinstance(c, RobotIsolated)]


# ---- 로봇이 다 기다리고 넘김(BLOCKED + handover): 관제는 다시 세지 않는다 ----
@pytest.mark.parametrize("step, seconds", [("handover", 0.8), ("", 3.0)])
def test_the_carrier_gets_another_way_right_after_the_handover(step, seconds):
    world = on_the_way(replace(load_params(), blocked_mark_s=5.0), True, 0.45)
    world.said, world.dodge = ("BLOCKED", step), True
    world.run(seconds)
    assert ("ZONE_MARKED_BLOCKED" in world.codes("pode1")) is (step == "handover")


def test_one_handover_report_is_not_enough():
    """새 goal 바로 뒤에 오는 앞 goal의 묵은 보고 하나로는 표시하지 않는다."""
    world = on_the_way(load_params(), True, 0.45)
    world.said, world.dodge = ("BLOCKED", "handover"), True
    world.run(0.3)
    world.said = ("RECOVERING", "wait")
    world.run(3.0)
    assert "ZONE_MARKED_BLOCKED" not in world.codes("pode1")
