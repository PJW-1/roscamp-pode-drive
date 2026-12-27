"""돌아가는 통로 고르기(return_aisle, 12-28 사용자 결정): 출고대 · 주차에서 작업대 줄 입구 Q2로 갈 때
관제가 가운데 · 남쪽 통로의 예상 시간(길이 / 속도 + 다른 로봇을 기다릴 시간)을 견줘 하나를 고르고,
중간 지점(M_E, GAP_S)을 거치는 goal 둘로 알린다.

- 꺼져 있으면 예전처럼 Q2 하나로 보내고 통로는 Nav2가 고른다.
- 차이가 1초 안이면 짧은 쪽이다. 막힘으로 표시된 통로는 뺀다. 둘 다 막혔으면 예전처럼 보낸다.
- 떠난 뒤에는 그 통로가 막혔을 때만 바꾼다.
- 중간 지점은 지나가기만 하므로 쥐지 않는다. 남쪽 통로 어귀 E-3은 예전처럼 지나가는 동안 쥔다.
"""
import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import EventOut, MoveOrderCmd
from fleet_core.common.params import load_params
from fleet_core.fleet_map import NAV_GOAL, FleetMapError, fleet_map_from_text, load_fleet_map
from fleet_core.traffic.zone.aisles import TIE_S, span_in, timed
from fleet_core.traffic.zone.robots import Goal
from fleet_core.traffic.zone.routes import eta_speed
from zone_harness import Harness

SITE = load_fleet_map("v7")
MIDDLE, SOUTH = SITE.aisles


def world_with(on=True, **starts):
    return Harness(layout="v7", params=replace(load_params(), return_aisle=on),
                   starts=starts or {"pode1": "O"})


def nav_ends(world, robot="pode1") -> list:
    """마지막으로 새로 낸 order의 base에 든 Nav2 goal 끝 지점들."""
    orders = [c for c in world.commands
              if isinstance(c, MoveOrderCmd) and c.robot == robot and c.update_id == 0]
    return [s.end_node for s in orders[-1].base if s.mode == NAV_GOAL]


def told(world, code) -> list:
    return [e.detail for e in world.events if isinstance(e, EventOut) and e.code == code]


def go(world, robot="pode1", seconds=0.3):
    world.report()
    world.call("WORK", robot)
    world.run(seconds)


def stand_in(world, robot, aisle):
    """로봇을 통로 한가운데 세운다(goal 없음)."""
    x0, y0, x1, y1 = aisle.rect
    world.bots[robot].x, world.bots[robot].y = (x0 + x1) / 2, (y0 + y1) / 2


# ---- 끔 ----
def test_the_params_files_keep_the_switch_off():
    assert load_params().return_aisle is False


def test_off_a_robot_from_the_station_gets_one_goal_to_the_line():
    world = world_with(on=False)
    go(world)
    assert nav_ends(world) == ["Q2"]
    assert not told(world, "AISLE_CHOSEN")


# ---- 켬: 빈 바닥에서는 짧은 남쪽 ----
@pytest.mark.parametrize("start", ["O", "P-1", "P-2", "P-3"])
def test_on_an_empty_floor_the_shorter_south_aisle_wins(start):
    world = world_with(pode1=start)
    go(world)
    assert nav_ends(world) == ["GAP_S", "Q2"]
    (why,) = told(world, "AISLE_CHOSEN")
    assert why.startswith("south by GAP_S") and "middle" in why


def test_both_goals_come_in_one_base_so_the_robot_does_not_stop_between_them():
    world = world_with()
    go(world)
    order = next(c for c in world.commands if isinstance(c, MoveOrderCmd))
    assert [s.end_node for s in order.base] == ["O_OUT", "GAP_S", "Q2"]


def test_the_robot_reaches_the_dock_by_the_chosen_aisle():
    world = world_with()
    go(world)
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION")
    assert len(told(world, "AISLE_CHOSEN")) == 1 and not told(world, "AISLE_CHANGED")
    assert world.problems == []


# ---- 예상 시간 ----
def test_a_robot_standing_in_the_south_aisle_sends_the_next_one_by_the_middle():
    world = world_with(pode1="O", pode2="P-1")
    stand_in(world, "pode2", SOUTH)
    go(world)
    assert nav_ends(world) == ["M_E", "Q2"]
    (why,) = told(world, "AISLE_CHOSEN")
    assert why.startswith("middle by M_E") and "for pode2" in why


def picked(world, name="pode1"):
    m = world.traffic._robots[name]
    return world.traffic._pick_aisle(m, (m.x, m.y), m.node)


def ready(**starts):
    """pode1이 출고대에서 떠나기 바로 앞(TO_WORK)인 세계. 아직 틱은 돌지 않았다."""
    world = world_with(**{"pode1": "O", "pode2": "P-1", **starts})
    world.report()
    world.traffic._robots["pode1"].phase = "TO_WORK"
    return world


def drives(world, monkeypatch, way):
    """pode2가 이 (x, y, s) 길을 달린다고 본다."""
    monkeypatch.setattr(world.traffic, "_timed_way", lambda r: way if r.name == "pode2" else None)


def test_one_second_apart_the_shorter_way_wins_and_beyond_it_the_faster(monkeypatch):
    world = ready()
    traffic, m = world.traffic, world.traffic._robots["pode1"]
    south = traffic._aisle_time(m, SOUTH, (m.x, m.y), 0.0)[0]
    middle = traffic._aisle_time(m, MIDDLE, (m.x, m.y), 0.0)[0]
    assert south < middle
    for wait, best in ((middle - south + 0.9 * TIE_S, "south"), (middle - south + 1.1 * TIE_S, "middle")):
        monkeypatch.setattr(traffic, "_aisle_wait_s",
                            lambda r, aisle, *_, w=wait: w if aisle.id == "south" else 0.0)
        assert picked(world).id == best


def test_an_oncoming_robot_costs_the_time_until_it_leaves_the_aisle(monkeypatch):
    world = ready()
    x0, _, x1, _ = SOUTH.rect
    drives(world, monkeypatch, [(x1 + 0.1, 0.2, 0.0), (x0 - 0.1, 0.2, 20.0)])
    r = world.traffic._robots["pode2"]
    leaves = 20.0 * (x1 + 0.1 - x0) / (x1 - x0 + 0.2)
    assert world.traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == pytest.approx(leaves - 5.0)
    assert world.traffic._aisle_wait_s(r, MIDDLE, 5.0, 14.0) == 0.0
    # 내가 들기 전에 나가거나 내가 나간 뒤에 들어오면 기다리지 않는다
    assert world.traffic._aisle_wait_s(r, SOUTH, 21.0, 30.0) == 0.0
    late = [(x, y, t + 100.0) for x, y, t in [(x1 + 0.1, 0.2, 0.0), (x0 - 0.1, 0.2, 20.0)]]
    drives(world, monkeypatch, late)
    assert world.traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == 0.0


def test_a_robot_ahead_the_same_way_costs_only_what_it_slows_me(monkeypatch):
    world = ready()
    x0, _, x1, _ = SOUTH.rect
    r = world.traffic._robots["pode2"]
    for leaves, wait in ((9.0, 0.0), (20.0, 6.0)):
        drives(world, monkeypatch, [(x0, 0.2, 0.0), (x1, 0.2, leaves), (x1 + 0.1, 0.2, leaves + 1.0)])
        assert world.traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == pytest.approx(wait)


def test_standing_robots_cost_the_fixed_times_of_the_route_price():
    world = ready()
    traffic, r = world.traffic, world.traffic._robots["pode2"]
    r.x, r.y = 1.1, 0.2
    r.phase = "TO_PARK"
    assert traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == load_params().dock_wait_estimate_s
    r.phase = "PARKED"
    assert traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == 300.0
    r.phase, r.goal = "TO_PARK", Goal("move", 1)  # 달리는 중이지만 언제 나갈지 모른다
    assert traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == 6.0
    r.goal, r.health.fault = None, "ERROR"
    assert traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == 300.0
    r.health.fault = "OUT_OF_SERVICE"
    assert traffic._aisle_wait_s(r, SOUTH, 5.0, 14.0) == 0.0


def test_span_in_and_timed_follow_the_polyline():
    way = timed([(0.0, 0.2), (2.0, 0.2)], 0.1, 3.0)
    came, left, east, stays = span_in(SOUTH.rect, way)
    assert came == pytest.approx(3.0 + 6.54) and left == pytest.approx(3.0 + 15.74)
    assert east > 0.8 and stays is False
    assert span_in(MIDDLE.rect, way) is None


def test_the_expected_time_is_the_length_over_the_eta_speed():
    world = ready()
    m = world.traffic._robots["pode1"]
    total, length, wait, who = world.traffic._aisle_time(m, SOUTH, SITE.node_pose("O_OUT"), 0.0)
    pts = [SITE.node_pose(n) for n in ("O_OUT", "E-3", "GAP_S", "Q2")]
    assert length == pytest.approx(sum(math.dist(a, b) for a, b in zip(pts, pts[1:], strict=False)))
    assert (wait, who) == (0.0, "")
    assert total == pytest.approx(length / eta_speed(world.params, NAV_GOAL))


# ---- 막힌 통로 ----
def mark(world, aisle):
    x0, y0, x1, y1 = aisle.rect
    world.traffic._mark_book.mark("pode2", ((x0 + x1) / 2, (y0 + y1) / 2), [], world.now)


def test_a_marked_aisle_is_left_out():
    world = world_with(pode1="O", pode2="P-1")
    world.report()
    mark(world, SOUTH)
    go(world)
    assert nav_ends(world) == ["M_E", "Q2"]
    assert "south is blocked at" in told(world, "AISLE_CHOSEN")[0]


def test_with_both_aisles_marked_the_robot_goes_as_before():
    world = world_with(pode1="O", pode2="P-1")
    world.report()
    mark(world, SOUTH)
    mark(world, MIDDLE)
    go(world)
    assert nav_ends(world) == ["Q2"]
    assert not told(world, "AISLE_CHOSEN")


def test_a_block_without_a_place_shuts_the_aisle_for_every_robot():
    world = ready()
    edge = world.traffic._aisle_edges(SOUTH, "O_OUT", SITE.node_pose("O_OUT"), ("HALL",))[0]
    world.traffic._shut_aisle(edge, world.now + 45.0)
    assert picked(world).id == "middle"
    world.traffic._aisle_shut["south"] = world.now  # 때가 지났다
    assert picked(world).id == "south"


def test_blocked_on_the_way_the_robot_changes_to_the_other_aisle():
    world = world_with()
    world.obstacles.append((0.95, 0.294, 0.05))  # 하네스 로봇은 O_OUT에서 GAP_S로 곧게 간다
    go(world)
    assert nav_ends(world) == ["GAP_S", "Q2"]
    assert world.run_until(lambda: told(world, "AISLE_CHANGED"), 90.0), "\n".join(world.log[-20:])
    assert told(world, "AISLE_CHANGED")[0].startswith("middle by M_E")
    assert nav_ends(world) == ["M_E", "Q2"]


# ---- 떠난 뒤 ----
def test_after_leaving_the_choice_stays_even_when_the_other_aisle_gets_faster(monkeypatch):
    world = world_with(pode1="O", pode2="P-1")
    go(world)
    world.run(8.0)  # O_OUT을 지났다
    traffic = world.traffic
    monkeypatch.setattr(traffic, "_aisle_wait_s", lambda r, aisle, *_: 99.0 if aisle.id == "south" else 0.0)
    m = traffic._robots["pode1"]
    assert m.aisle.id == "south" and picked(world).id == "south"
    world.run(6.0)
    assert not told(world, "AISLE_CHANGED")


def test_at_the_line_the_choice_is_forgotten():
    world = world_with()
    go(world)
    assert world.run_until(lambda: world.bots["pode1"].x > SOUTH.rect[2] + 0.02)
    world.run(0.2)
    assert world.traffic._robots["pode1"].aisle is None


# ---- 쥐는 것 ----
def test_the_passing_point_is_not_held_and_the_bay_mouth_is():
    world = world_with()
    go(world, seconds=1.0)
    held = world.traffic.grants.nodes_of("pode1")
    assert "GAP_S" not in held and {"E-3", "Q2"} <= set(held)
    assert world.run_until(lambda: world.bots["pode1"].x > 1.2)
    assert "E-3" not in world.traffic.grants.nodes_of("pode1")


def test_a_robot_may_follow_another_through_the_same_aisle():
    world = world_with(pode1="P-3", pode2="P-1")
    go(world)
    world.call("WORK", "pode2")
    assert world.run_until(lambda: nav_ends(world, "pode1") and any(
        isinstance(c, MoveOrderCmd) and c.robot == "pode2" for c in world.commands), 120.0)
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION")
    assert world.problems == []


# ---- 걸리지 않는 곳 ----
def test_a_robot_already_inside_an_aisle_or_east_of_it_goes_straight():
    world = ready()
    m = world.traffic._robots["pode1"]
    for xy in ((1.05, 0.55), (1.65, 0.55)):
        assert world.traffic._pick_aisle(m, xy, "") is None


def test_a_robot_going_to_park_is_not_sent_by_an_aisle():
    world = ready()
    world.traffic._robots["pode1"].phase = "TO_PARK"
    assert picked(world) is None


# ---- 지도 검사 ----
def test_the_map_file_names_the_two_aisles():
    assert [(a.id, a.to, a.via) for a in SITE.aisles] == [("middle", "Q2", "M_E"), ("south", "Q2", "GAP_S")]
    assert [name for name, _, _ in SOUTH.way] == ["E-3"] and [name for name, _, _ in MIDDLE.way] == [""]


@pytest.mark.parametrize("old, new, why", [
    ("{id: south, to: Q2", "{id: middle, to: Q2", "its own id"),
    ("{id: south, to: Q2, via: GAP_S", "{id: south, to: Q1, via: GAP_S", "must lead to Q2"),
    ("to: Q2, via: M_E, rect", "to: Q2, via: E-3, rect", "must be a fork"),
    ("to: Q2, via: M_E, rect", "to: Q2, via: O_OUT, rect", "no nav goal edge"),
    ("rect: [0.654, 0.0, 1.574, 0.364]", "rect: [0.654, 0.0, 1.70, 0.364]", "must stand outside"),
    ("way: [[0.60, 0.58]]", "way: [[0.90, 0.58]]", "west of"),
    ("rect: [0.654, 0.0, 1.574, 0.364]", "rect: [0.654, 0.80, 1.574, 0.98]", "does not pass"),
    ("way: [E-3]", "way: []", "does not pass"),
])
def test_a_wrong_aisle_is_refused(old, new, why):
    text = SITE.source_text
    assert text.count(old) == 1
    with pytest.raises(FleetMapError, match=why):
        fleet_map_from_text(text.replace(old, new))
