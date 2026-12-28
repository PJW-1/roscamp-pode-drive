"""길 값의 기다림을 예측값으로(wait_from_eta, 12-28 사용자 결정).

길 값에 더하던 고정 시간(도크 30 s, 급행에서 앞 로봇 뒤 4 s, 다 찬 구역 6 s) 대신
max(0, 그 자리가 비는 때 - 내가 허락을 기다릴 자리에 닿는 때)를 쓴다.

- 꺼져 있으면 값이 예전 그대로다.
- 예측할 수 없으면 고정값이다. 고장 · 주차로 선 로봇의 300 s와 막힌 구간 빼기는 그대로다.
- 달리는 중에는 새 길이 KEEP_WAY_S보다 많이 빠를 때만 바꾼다.
"""
import math
from dataclasses import replace
from pathlib import Path

import pytest
from fleet_core.common.commands import MoveOrderCmd
from fleet_core.common.params import load_params
from fleet_core.fleet_map import DOCK_IN, shortest_path
from fleet_core.traffic.mission import AT_STATION, OUT_OF_SERVICE, PARKED, TO_OUTBOUND, TO_WORK
from fleet_core.traffic.zone.goals import STANDING_WAIT_S, TRANSIT_WAIT_S
from fleet_core.traffic.zone.merge_pace import DockUse
from fleet_core.traffic.zone.routes import Route, eta_speed, speed
from fleet_core.traffic.zone.waits import KEEP_WAY_S
from zone_harness import Harness

DATA = Path(__file__).parents[1] / "fleet_core" / "data"


def world_with(on=True, front=True, **starts):
    world = Harness(layout="v7", params=replace(load_params(), wait_from_eta=on),
                    starts=starts or {"pode1": "W", "pode2": "P-2", "pode3": "P-3"}, dock_front=front)
    world.report()
    return world


def extra(world, robot, a, b, at=(0.0, 0.0)) -> float:
    """robot이 구간 a -> b에 치르는 값에서 달리는 값을 뺀 것(기다림)."""
    t = world.traffic
    edge = t.site.edge(a, b)
    return t._cost(t._robots[robot])(edge, at) - edge.price_m / speed(t.params, edge.mode)


def hold(world, robot, zones=(), nodes=(), lanes=None):
    t = world.traffic
    for zone in t.grants.held_by(robot):
        t.grants.release_zone(robot, zone)
    for node in t.grants.nodes_of(robot):
        t.grants.release_node(robot, node)
    assert t.grants.take(robot, zones, nodes, lanes)
    return t._robots[robot]


def dock_in_use(world, robot, station, since, past=()):
    """robot이 station에 도킹해 since에 도크를 쓰기 시작했다."""
    t = world.traffic
    dock = t.site.stations[station].dock
    front = t.site.fronts[dock].node
    m = hold(world, robot, [t.site.nodes[dock].zone], [dock, front])
    m.phase, m.dest, m.node, m.goal = AT_STATION, station, dock, None
    use = t._dock_uses[dock] = DockUse(robot, since)
    use.past.extend(past)
    return m


def going(world, robot, station):
    m = world.traffic._robots[robot]
    m.phase, m.dest, m.asked_at = TO_OUTBOUND if station == "OUTBOUND" else TO_WORK, station, 0.0
    return m


# ---- 끔 ----
@pytest.mark.parametrize("name", ["fleet_params.yaml", "fleet_params_real.yaml"])
def test_the_params_files_keep_the_switch_off(name):
    assert load_params(DATA / name).wait_from_eta is False


def test_off_keeps_the_fixed_values_whenever_i_arrive():
    world = world_with(on=False)
    dock_in_use(world, "pode2", "OUTBOUND", world.now)
    going(world, "pode1", "OUTBOUND")
    assert extra(world, "pode1", "O_IN", "O_F") == pytest.approx(TRANSIT_WAIT_S + STANDING_WAIT_S)
    assert extra(world, "pode1", "O_IN", "O_F", (500.0, 500.0)) == pytest.approx(TRANSIT_WAIT_S + STANDING_WAIT_S)
    hold(world, "pode3", ["EXPRESS"], [], {"EXPRESS": "W_X"})
    world.now += 100.0
    assert extra(world, "pode1", "W_X", "O_X") == pytest.approx(world.params.lane_follow_gap_s)


# ---- 급행에서 앞 로봇 뒤 ----
def test_the_gap_behind_the_robot_ahead_counts_from_when_it_got_the_lane():
    world = world_with()
    hold(world, "pode3", ["EXPRESS"], [], {"EXPRESS": "W_X"})
    world.now += 1.0
    assert extra(world, "pode1", "W_X", "O_X") == pytest.approx(world.params.lane_follow_gap_s - 1.0)
    assert extra(world, "pode1", "W_X", "O_X", (2.0, 2.0)) == pytest.approx(world.params.lane_follow_gap_s - 3.0)
    world.now += 10.0
    assert extra(world, "pode1", "W_X", "O_X") == 0.0


def test_a_robot_that_broke_down_in_the_lane_keeps_the_fixed_value():
    world = world_with()
    hold(world, "pode3", ["EXPRESS"], [], {"EXPRESS": "W_X"}).health.fault = OUT_OF_SERVICE
    world.now += 10.0
    assert extra(world, "pode1", "W_X", "O_X") == pytest.approx(world.params.lane_follow_gap_s)


def test_a_robot_that_has_come_to_the_lane_end_has_the_lane_already():
    world = world_with()
    hold(world, "pode3", ["EXPRESS"], [], {"EXPRESS": "W_X"})
    assert extra(world, "pode1", "O_X", "O_F") == 0.0


# ---- 도크 ----
def test_a_busy_dock_costs_the_time_it_still_takes():
    world = world_with()
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0, 24.0])
    going(world, "pode1", "OUTBOUND")
    world.now += 5.0
    assert extra(world, "pode1", "O_IN", "O_F") == pytest.approx(22.0 - 5.0)  # 앞 자리의 300 s도 이 값에 든다
    assert extra(world, "pode1", "O_IN", "O_F", (12.0, 12.0)) == pytest.approx(22.0 - 5.0 - 12.0)
    assert extra(world, "pode1", "O_IN", "O_F", (40.0, 40.0)) == 0.0


def test_the_wait_counts_from_the_last_spot_where_i_can_stand():
    """그 구간을 떠나려면 도크까지 허락받아야 하므로, 구간 가운데에 닿는 때가 아니라 떠나는 때로 잰다."""
    world = world_with()
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0])
    going(world, "pode1", "OUTBOUND")
    assert extra(world, "pode1", "O_IN", "O_F", (15.0, 9.0)) == pytest.approx(20.0 - 9.0)


def test_the_first_use_of_a_dock_takes_the_estimate():
    world = world_with()
    dock_in_use(world, "pode2", "OUTBOUND", world.now)
    going(world, "pode1", "OUTBOUND")
    assert extra(world, "pode1", "O_IN", "O_F") == pytest.approx(world.params.dock_wait_estimate_s)


def test_a_dock_behind_a_robot_that_goes_first_keeps_the_fixed_value():
    world = world_with()
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0])
    going(world, "pode1", "OUTBOUND").asked_at = 5.0
    going(world, "pode3", "OUTBOUND")  # 내 앞 차례
    assert extra(world, "pode1", "O_IN", "O_F") == pytest.approx(TRANSIT_WAIT_S + 20.0)


def test_a_broken_robot_in_the_dock_keeps_the_fixed_values():
    world = world_with()
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0]).health.fault = OUT_OF_SERVICE
    going(world, "pode1", "OUTBOUND")
    assert extra(world, "pode1", "O_IN", "O_F") == pytest.approx(TRANSIT_WAIT_S + STANDING_WAIT_S)


def test_without_the_front_spots_the_dock_itself_is_predicted():
    world = world_with(front=False)
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0])
    going(world, "pode1", "OUTBOUND")
    assert extra(world, "pode1", "O_IN", "O") == pytest.approx(20.0)


def test_the_dock_times_are_measured_with_the_pace_switch_off():
    world = world_with()
    assert not world.params.merge_slowdown
    world.call("WORK", "pode1")
    assert world.run_until(lambda: world.phase("pode1") == "AT_STATION", 60.0)
    world.run(2.0)
    world.call("OUTBOUND", "pode1")
    assert world.run_until(lambda: world.traffic._dock_uses["W"].past, 60.0)


# ---- 다 찬 구역 ----
def drive(world, robot, edges, at_edge=0):
    """robot이 edges를 막힘없이 달리는 중이다."""
    t = world.traffic
    zones = dict.fromkeys(z for e in edges for z in e.zones)
    m = hold(world, robot, zones, [e.b for e in edges], {e.lane: e.a for e in edges[:2] if e.lane})
    m.x, m.y = edges[at_edge].points[0]
    m.route = Route(edges[-1].b, edges, granted=len(edges), sent=len(edges))
    m.goal, m.phase, m.dest = object(), TO_OUTBOUND, "OUTBOUND"
    m.goal = type("G", (), {"mode": "follow_path", "id": 1, "edges": len(edges), "kind": "MOVE"})()
    return t


def test_a_full_zone_frees_when_the_robot_inside_has_left_it():
    world = world_with(pode1="W", pode2="W_X", pode3="P-3")
    t = drive(world, "pode2", [world.site.edge("W_X", "O_X"), world.site.edge("O_X", "O_F")])
    wait = extra(world, "pode1", "W", "W_X")
    (x0, _, _, _), = world.site.zones["J_E"].rects
    gap = t.params.footprint_radius_m + t.params.release_margin_m
    from_x = world.site.nodes["W_X"].x
    # 급행 들머리의 서쪽 끝에서 놓는 거리만큼 나가는 때
    assert wait == pytest.approx((from_x - (x0 - gap)) / eta_speed(t.params, "follow_path"), abs=0.15)
    assert extra(world, "pode1", "W", "W_X", (wait + 1.0, wait + 1.0)) == 0.0


def test_a_full_zone_with_a_standing_robot_keeps_the_fixed_value():
    world = world_with(pode1="W", pode2="W_X", pode3="P-3")
    hold(world, "pode2", ["J_E"], [])
    assert extra(world, "pode1", "W", "W_X") == pytest.approx(TRANSIT_WAIT_S)


# ---- 남이 선 노드 ----
def test_a_spot_frees_when_the_dock_its_robot_waits_for_frees():
    world = world_with(pode1="P-1", pode2="O", pode3="O_IN")
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[20.0])
    h = going(world, "pode3", "OUTBOUND")
    h.watch.wait.key = ("OUT_DOCK",)
    clear = world.params.node_clear_m / eta_speed(world.params, "nav_goal")
    assert extra(world, "pode1", "O_OUT", "O_IN") == pytest.approx(20.0 + clear)
    h.watch.wait.key = ("Q1",)  # 다른 자리를 기다린다: 언제 떠날지 모른다
    assert extra(world, "pode1", "O_OUT", "O_IN") == pytest.approx(world.params.dock_wait_estimate_s)


@pytest.mark.parametrize("why", ["broken", "parked"])
def test_a_broken_or_parked_robot_on_a_node_still_costs_300_s(why):
    world = world_with(pode1="P-1", pode2="P-2", pode3="O_IN")
    h = world.traffic._robots["pode3"]
    if why == "broken":
        h.health.fault = OUT_OF_SERVICE
    else:
        h.phase = PARKED
    assert extra(world, "pode1", "O_OUT", "O_IN") == pytest.approx(STANDING_WAIT_S)


def test_a_blocked_edge_stays_out():
    world = world_with()
    world.traffic._blocked["W", "W_X"] = world.now + 10.0
    assert math.isinf(extra(world, "pode1", "W", "W_X"))


# ---- 한 구간에서 여러 자리를 기다리면 가장 늦은 것만 ----
def test_waits_on_one_edge_do_not_add_up():
    world = world_with(front=False)
    dock_in_use(world, "pode2", "OUTBOUND", world.now, past=[3.0])
    hold(world, "pode3", ["EXPRESS"], [], {"EXPRESS": "O_X"})
    going(world, "pode1", "OUTBOUND")
    t = world.traffic
    edge = replace(t.site.edge("O_X", "O"), a="W_X")  # 급행과 도크를 한 구간에 지나는 길
    t.grants._direction["EXPRESS"] = "W_X"
    got = t._cost(t._robots["pode1"])(edge) - edge.price_m / speed(t.params, edge.mode)
    assert got == pytest.approx(max(3.0, t.params.lane_follow_gap_s))


# ---- 길 찾기: 닿을 때쯤 비는 자리는 돌아가지 않는다 ----
class ToyEdge:
    def __init__(self, a, b, s):
        self.a, self.b, self.price_m = a, b, s


class Toy:
    """S -> A -> G는 짧지만 A -> G가 10초 뒤에 빈다. S -> B -> G는 길다."""

    def __init__(self, near, far):
        self.edges = [ToyEdge("S", "A", near), ToyEdge("A", "G", 1.0), ToyEdge("S", "B", far), ToyEdge("B", "G", 1.0)]

    def edges_from(self, node):
        return [e for e in self.edges if e.a == node]


@pytest.mark.parametrize("near, far, by", [(2.0, 8.0, "B"), (9.0, 11.0, "A")])
def test_the_search_uses_the_time_i_get_there(near, far, by):
    def cost(edge, at):
        return edge.price_m + (max(0.0, 10.0 - at) if (edge.a, edge.b) == ("A", "G") else 0.0)
    way = shortest_path(Toy(near, far), "S", "G", cost, 0.0, lambda at, edge, seconds: at + seconds)
    assert [e.b for e in way] == [by, "G"]


# ---- 작업대에서 나갈 길 ----
def leaves_behind(on, since):
    """pode2가 급행 끝 O_X를 지난 뒤 아직 급행에 있을 때 W의 pode1이 출고로 떠난다. 첫 구간 끝을 돌려준다."""
    world = world_with(on, pode1="W", pode2="O_X", pode3="P-3")
    hold(world, "pode2", ["EXPRESS"], [], {"EXPRESS": "W_X"})
    world.traffic._still_needed = lambda m: ({"EXPRESS"}, set()) if m.name == "pode2" else (set(), set())
    world.traffic.grants._holders["EXPRESS"]["pode2"] = world.now - since
    world.call("OUTBOUND", "pode1")
    world.run(0.3)
    cmd = next(c for c in world.commands if isinstance(c, MoveOrderCmd) and c.robot == "pode1")
    return cmd.base[0].end_node


def test_the_express_is_taken_once_the_gap_is_over():
    assert leaves_behind(False, since=9.0) == "M_E"
    assert leaves_behind(True, since=9.0) == "O_X"


def test_the_middle_way_is_taken_while_the_gap_runs():
    assert leaves_behind(True, since=0.0) == "M_E"


# ---- 가던 길 지키기 ----
def two_ways(world):
    site = world.site
    express = [site.edge("W", "W_X"), site.edge("W_X", "O_X"), site.edge("O_X", "O_F"), site.dock_ins["O"]]
    middle = [site.edge("W", "M_E"), site.edge("M_E", "O_IN"), site.edge("O_IN", "O_F"), site.dock_ins["O"]]
    return express, middle


def ways_cost(world, robot):
    t = world.traffic
    return t._cost(t._robots[robot]), (0.0, 0.0)


def test_a_little_faster_way_does_not_turn_the_robot():
    world = world_with()
    express, middle = two_ways(world)
    going(world, "pode1", "OUTBOUND")
    cost, at = ways_cost(world, "pode1")
    t = world.traffic
    gain = t._spent(cost, middle[:-1]) - t._spent(cost, express[:-1])
    assert 0.0 < gain <= KEEP_WAY_S and middle[-1].mode == DOCK_IN
    assert t._keeps_way(cost, middle, express, at)


def test_a_much_faster_way_turns_the_robot():
    world = world_with()
    express, middle = two_ways(world)
    world.traffic._robots["pode3"].phase = PARKED
    hold(world, "pode3", [], ["M_E"])
    cost, at = ways_cost(world, "pode1")
    assert not world.traffic._keeps_way(cost, middle, express, at)


def test_a_blocked_way_is_left_at_once():
    world = world_with()
    express, middle = two_ways(world)
    world.traffic._blocked["M_E", "O_IN"] = world.now + 10.0
    cost, at = ways_cost(world, "pode1")
    assert not world.traffic._keeps_way(cost, middle, express, at)


def test_another_aisle_is_followed_because_it_is_chosen_only_when_mine_is_shut():
    world = world_with()
    express, middle = two_ways(world)
    cost, at = ways_cost(world, "pode1")
    assert not world.traffic._keeps_way(cost, [replace(middle[0], aisle="middle"), *middle[1:]], express, at)


def test_off_the_way_ahead_changes_as_before():
    world = world_with(on=False)
    express, middle = two_ways(world)
    cost, at = ways_cost(world, "pode1")
    assert not world.traffic._keeps_way(cost, middle, express, at)


# ---- 시계가 시작하는 자리: 후진한 뒤, 달리는 길 뒤에 도크까지 이을 때 ----
def clocks_of(world, call):
    """call 동안 길 찾기(_path)가 받은 시각들."""
    t, seen = world.traffic, []
    path = t._path

    def spy(*args, at=(0.0, 0.0), **kw):
        seen.append(at)
        return path(*args, at=at, **kw)
    t._path = spy
    call()
    del t._path
    return seen


@pytest.mark.parametrize("node, stands", [("O_IN", True), ("O_OUT", False)])
def test_the_way_after_backing_off_starts_when_the_robot_is_back(node, stands):
    """설 수 없는 노드(O_OUT)로 물러나면 그다음 구간까지 지금 자리에서 한꺼번에 허락받으므로 기다림은 지금부터 잰다."""
    world = world_with(pode1="O_X", pode2="P-2", pode3="P-3")
    m = going(world, "pode1", "OUTBOUND")
    m.avoid.retreat_to = node
    back = world.traffic._back_edge(m)
    took = back.length / world.params.retreat_speed_mps
    (at,) = clocks_of(world, lambda: world.traffic._way(m, "O"))
    assert took > 0.0 and at == pytest.approx((took, took if stands else 0.0))


def test_the_way_to_the_dock_past_a_waiting_spot_counts_only_what_is_left_to_drive():
    world = world_with(pode1="E-3", pode2="P-2", pode3="P-1")
    t, m = world.traffic, going(world, "pode1", "WORK")
    drive(world, "pode1", [world.site.edge("E-3", "Q2")])
    m.phase, m.dest = TO_WORK, "WORK"
    q2 = world.site.nodes["Q2"]
    m.x, m.y = q2.x - 0.12, q2.y  # Q2까지 1초쯤 남았다
    route = Route("Q1", [*m.route.edges, world.site.edge("Q2", "Q1")], granted=1)
    left = t._end_of(m, m.route, 1)[0]
    (at,) = clocks_of(world, lambda: t._through(m, route, 1))
    assert left < 3.0
    assert at[0] == pytest.approx(left + world.site.edge("Q2", "Q1").length / eta_speed(world.params, "follow_path"))


def test_the_way_to_the_dock_of_a_robot_that_starts_now_counts_all_of_it():
    world = world_with(pode1="E-3", pode2="P-2", pode3="P-1")
    m = going(world, "pode1", "WORK")
    route = Route("Q1", [world.site.edge("E-3", "Q2"), world.site.edge("Q2", "Q1")])
    (at,) = clocks_of(world, lambda: world.traffic._through(m, route))
    assert at[0] == pytest.approx(sum(e.length / eta_speed(world.params, e.mode) for e in route.edges))
