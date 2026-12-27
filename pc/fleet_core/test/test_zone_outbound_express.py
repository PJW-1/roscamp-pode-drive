"""직원통로로만 출고(outbound_express, 12-28 사용자 결정): 작업대 W에서 출고대 O로는 급행(EXPRESS)으로만 나간다.

- 꺼져 있으면 예전처럼 급행 끝자리 O_X를 남이 쥐었을 때 가운데 통로로 돌아 O_IN으로 간다.
- 켜면 O_X를 남이 쥐었어도 돌지 않는다. 앞 로봇이 O_X를 지나 도크까지 허락받아 달리고 있으면 간격을 두고 뒤따르고,
  서 있으면 W에서 그 자리를 기다린다.
- 급행이 막힘으로 표시된 동안만 가운데 통로로 나간다.
"""
from dataclasses import replace

import pytest
from fleet_core.common.commands import MoveOrderCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.grants import ZoneGrants
from zone_harness import Harness


def world_with(on, **starts):
    return Harness(layout="v7", params=replace(load_params(), outbound_express=on), starts=starts,
                   dock_front=True)


def first_nodes(world, robot) -> list:
    """처음 낸 order의 base 끝 지점들."""
    cmd = next((c for c in world.commands if isinstance(c, MoveOrderCmd) and c.robot == robot), None)
    return [] if cmd is None else [s.end_node for s in cmd.base]


def busy_station(on):
    """O에 pode3이 서 있고 O_X에 pode2가 기다릴 때 pode1이 W에서 출고로 간다."""
    world = world_with(on, pode1="W", pode2="O_X", pode3="O")
    world.report()
    for robot in ("pode3", "pode2", "pode1"):
        world.call("OUTBOUND", robot)
    world.run(3.0)
    return world


def test_the_params_file_keeps_the_switch_off():
    assert load_params().outbound_express is False


def test_off_the_robot_goes_around_when_the_express_end_is_taken():
    assert first_nodes(busy_station(False), "pode1")[0] == "M_E"


def test_on_it_waits_at_the_work_dock_for_the_express_end():
    world = busy_station(True)
    assert first_nodes(world, "pode1") == []
    assert world.view("pode1")["state"] == "TO_OUTBOUND"
    assert "O_X" in world.traffic.grants.waiting()["pode1"]


def test_on_it_leaves_by_the_express_once_the_robot_ahead_moves_on():
    world = busy_station(True)
    world.call("WORK", "pode3")  # 출고대가 빈다
    assert world.run_until(lambda: first_nodes(world, "pode1"), 120.0), "\n".join(world.log[-20:])
    assert first_nodes(world, "pode1")[0] == "O_X"
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION" or world.bots["pode1"].x < 0.7, 200.0)
    assert world.problems == []


@pytest.mark.parametrize("key", [("W", "W_X"), ("W_X", "O_X"), ("O_X", "O_F")])
def test_on_a_blocked_express_opens_the_middle_way(key):
    world = world_with(True, pode1="W")
    world.report()
    world.traffic._blocked[key] = world.now + 1000.0
    world.call("OUTBOUND", "pode1")
    world.run(1.0)
    assert first_nodes(world, "pode1")[0] == "M_E"


def test_on_an_empty_express_is_used():
    world = world_with(True, pode1="W")
    world.report()
    world.call("OUTBOUND", "pode1")
    world.run(1.0)
    assert first_nodes(world, "pode1")[0] == "O_X"


# ---- 뒤따르기 ----
def follow(on):
    """pode2가 W를 떠나 급행을 달리는 동안 pode1이 줄에서 W로 들어와 싣고 바로 출고로 간다."""
    world = world_with(on, pode1="Q1", pode2="W")
    world.report()
    world.call("OUTBOUND", "pode2")
    world.call("WORK", "pode1")
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION", 60.0)
    world.call("OUTBOUND", "pode1")
    assert world.run_until(lambda: out_nodes(world), 90.0)
    return world


def out_nodes(world) -> list:
    """pode1이 W를 떠나는 order의 base 끝 지점들."""
    orders = [c for c in world.commands if isinstance(c, MoveOrderCmd) and c.robot == "pode1" and c.update_id == 0]
    return [s.end_node for s in orders[1].base] if len(orders) > 1 else []


def test_on_it_follows_the_robot_ahead_before_that_one_leaves_the_express_end():
    world = follow(True)
    assert out_nodes(world)[0] == "O_X"
    assert world.traffic.grants.node_holder("O_X") == "pode2"  # 앞 로봇이 아직 쥐고 있다
    assert world.traffic.grants.claimed_by("pode1") == ("O_X",)
    assert world.run_until(lambda: world.traffic.grants.node_holder("O_X") == "pode1", 60.0)
    assert world.traffic.grants.claimed_by("pode1") == ()
    gap = world.bots["pode1"].x - world.bots["pode2"].x
    assert gap > 2 * world.params.footprint_radius_m
    world.run(30.0)
    assert world.problems == []


def test_a_follower_taken_out_by_hand_does_not_inherit_the_node():
    world = follow(True)
    core = world.traffic
    assert core.grants.claimed_by("pode1") == ("O_X",)
    core._robots["pode1"].base_until = 0.0  # base를 다 간 뒤에 사람이 치운다
    assert core.confirm_clear("pode1", core.grants.held_by("pode1"), "lifted") is not None
    assert core.grants.claimed_by("pode1") == ()
    core.grants.release_node("pode2", "O_X")
    assert core.grants.node_holder("O_X") == ""


def test_off_the_same_robot_goes_around():
    assert out_nodes(follow(False))[0] == "M_E"


# ---- 받기로 한 노드 ----
def grants():
    world = Harness(layout="v7", starts={"pode1": "P-1"})
    return ZoneGrants(world.site, lambda: 0.0)


def test_a_claimed_node_goes_to_the_follower_when_it_is_released():
    g = grants()
    assert g.take("a", (), ["O_X"]) and not g.take("b", (), ["O_X"])
    g.claim("b", "O_X")
    assert g.take("b", (), ["O_X"])
    assert g.node_holder("O_X") == "a" and g.nodes_of("b") == ()
    assert not g.take("c", (), ["O_X"])  # 셋째는 못 잡는다
    g.release_node("a", "O_X")
    assert g.node_holder("O_X") == "b" and g.nodes_of("b") == ("O_X",)


def test_a_dropped_claim_leaves_the_node_free():
    g = grants()
    g.take("a", (), ["O_X"])
    assert g.claim("b", "O_X") and g.claim("b", "O_X")
    assert not g.claim("c", "O_X")  # 먼저 받기로 한 로봇이 남는다
    g.unclaim("c", "O_X")  # 받지 못한 로봇은 남의 것을 지우지 못한다
    assert g.claimed_by("b") == ("O_X",) and g.claimed_by("c") == ()
    g.unclaim("b", "O_X")
    g.release_node("a", "O_X")
    assert g.node_holder("O_X") == ""


def test_a_refused_grant_leaves_no_claim(monkeypatch):
    world = world_with(True, pode1="Q1", pode2="W")
    world.report()
    world.call("OUTBOUND", "pode2")
    world.call("WORK", "pode1")
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION", 60.0)
    grants = world.traffic.grants
    monkeypatch.setattr(grants, "take", lambda *a, **k: False)
    monkeypatch.setattr(world.traffic, "_frees_in", lambda h, spot: 0.0)
    world.traffic._robots["pode2"].route.granted = len(world.traffic._robots["pode2"].route.edges)
    world.call("OUTBOUND", "pode1")
    world.traffic.tick()
    assert grants.claimed_by("pode1") == ()
