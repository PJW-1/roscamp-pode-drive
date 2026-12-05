"""ETA 속도 모델 자리 셋: follow_eta_speed_ratio(고정 경로 순항 비율), eta_depart_s · eta_depart_turn_rps(서 있다 출발할 때 시간).
기본값(1.0 · 0 · 0)이면 예전 계산과 비트 단위로 같다. depart_s는 서 있는 로봇의 관제 ETA(_eta_left_s)에만 더한다(test_zone_eta_stack.py)."""
import math
from dataclasses import replace

import pytest
import yaml
from fleet_core.common.params import DEFAULT_PARAMS, FleetParams, load_params
from fleet_core.fleet_map import FOLLOW_PATH, NAV_GOAL, RETREAT, load_fleet_map, shortest_path
from fleet_core.traffic.zone import routes
from fleet_core.traffic.zone.routes import PASS, STOP
from test_eta_speed_ratio import nav_and_rest
from test_zone_distance_left import ON, driving_to_n_w

P = load_params()
V7 = load_fleet_map("v7")
D2 = load_fleet_map("d2")
R = 0.9
SLOW = replace(P, follow_eta_speed_ratio=R)
DEPART = replace(P, eta_depart_s=0.5, eta_depart_turn_rps=1.0)
NEW_KEYS = {"follow_eta_speed_ratio": 1.0, "eta_depart_s": 0.0, "eta_depart_turn_rps": 0.0}


def all_edges():
    return [edge for site in (V7, D2) for edge in site.edges()]


def old_eta_speed(params, mode):
    """이 자리를 넣기 전의 eta_speed."""
    if mode == NAV_GOAL:
        return params.nav_speed_mps * params.nav_eta_speed_ratio
    return routes.speed(params, mode)


# ---- 기본값 ----

@pytest.mark.parametrize(("key", "default"), sorted(NEW_KEYS.items()))
def test_the_defaults_are_off_in_the_code_and_in_the_file(key, default):
    assert FleetParams.__dataclass_fields__[key].default == default
    assert yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))[key] == default
    assert getattr(P, key) == default


def test_the_default_eta_is_bit_for_bit_the_old_one():
    modes = {edge.mode for edge in all_edges()}
    assert {NAV_GOAL, FOLLOW_PATH} <= modes
    for mode in modes | {RETREAT}:
        assert routes.eta_speed(P, mode) == old_eta_speed(P, mode)
    for edge in all_edges():
        assert routes.travel_s(P, [edge]) == edge.length / old_eta_speed(P, edge.mode)


def test_the_default_depart_time_is_zero_everywhere():
    for edge in all_edges():
        x, y = edge.points[0]
        for yaw in (-3.0, 0.0, 1.5708, 3.0):
            assert routes.depart_s(P, [edge], x, y, yaw) == 0.0


# ---- 고정 경로 순항 비율 ----

def test_the_follow_ratio_slows_only_the_follow_path_eta_speed():
    assert routes.eta_speed(SLOW, FOLLOW_PATH) == P.follow_speed_mps * R
    assert routes.eta_speed(SLOW, NAV_GOAL) == routes.eta_speed(P, NAV_GOAL)
    assert routes.eta_speed(SLOW, RETREAT) == routes.eta_speed(P, RETREAT)
    for mode in (NAV_GOAL, FOLLOW_PATH, RETREAT):
        assert routes.speed(SLOW, mode) == routes.speed(P, mode), "길 비용 속도는 그대로"


def test_the_follow_ratio_grows_the_time_left_on_a_fixed_path():
    fixed = shortest_path(V7, "Q2", "W")
    assert {edge.mode for edge in fixed} == {FOLLOW_PATH}
    assert routes.left_s(SLOW, fixed, 1.75, 0.16) == pytest.approx(routes.left_s(P, fixed, 1.75, 0.16) / R)
    assert routes.travel_s(SLOW, fixed) == pytest.approx(routes.travel_s(P, fixed) / R)


def test_the_follow_ratio_leaves_nav_goal_time_left_alone():
    run = shortest_path(V7, "E-1", "Q2")
    assert {edge.mode for edge in run} == {NAV_GOAL}
    assert routes.left_s(SLOW, run, 0.60, 0.24) == routes.left_s(P, run, 0.60, 0.24)


@pytest.mark.parametrize("ending", [PASS, STOP])
def test_the_fleet_eta_grows_by_one_over_the_ratio_only_on_the_fixed_path_part(ending):
    world, _, m = driving_to_n_w()
    nav, rest = nav_and_rest(world, m, ending)
    world.traffic.params = replace(ON, follow_eta_speed_ratio=R)
    slow_nav, slow_rest = nav_and_rest(world, m, ending)
    assert rest > 0
    assert slow_nav == nav
    assert slow_rest == pytest.approx(rest / R)


@pytest.mark.parametrize("ratio", [1.0, 0.5, 0.01, 1])
def test_a_follow_ratio_in_zero_to_one_is_taken(ratio):
    assert replace(P, follow_eta_speed_ratio=ratio).follow_eta_speed_ratio == ratio


@pytest.mark.parametrize("ratio", [0.0, -0.1, 1.01, 2.0, math.nan, math.inf, True, False, "0.9", None])
def test_a_follow_ratio_outside_zero_to_one_is_refused(ratio):
    with pytest.raises(ValueError, match="follow_eta_speed_ratio"):
        replace(P, follow_eta_speed_ratio=ratio)


def test_a_follow_ratio_so_small_the_eta_speed_is_zero_is_refused():
    assert P.follow_speed_mps * 5e-324 == 0.0
    with pytest.raises(ValueError, match="follow_eta_speed_ratio"):
        replace(P, follow_eta_speed_ratio=5e-324)


# ---- 출발 시간 ----

def first_edge(a="E-1", b="Q2"):
    return shortest_path(V7, a, b)


def start_of(edges):
    return routes._pieces(edges[0])[0]


def test_depart_time_is_the_fixed_part_when_already_facing_the_first_piece():
    edges = first_edge()
    (ax, ay), (bx, by) = start_of(edges)
    facing = routes.heading((ax, ay), (bx, by))
    assert routes.depart_s(replace(P, eta_depart_s=0.5), edges, ax, ay, facing) == pytest.approx(0.5)
    assert routes.depart_s(DEPART, edges, ax, ay, facing) == pytest.approx(0.5)


@pytest.mark.parametrize("turn", [0.3, -0.3, 1.2, -2.0, 3.0])
def test_depart_time_adds_the_turn_angle_over_the_turn_rate(turn):
    edges = first_edge()
    (ax, ay), (bx, by) = start_of(edges)
    facing = routes.heading((ax, ay), (bx, by))
    yaw = facing - turn
    only_turn = replace(P, eta_depart_turn_rps=0.5)
    assert routes.depart_s(only_turn, edges, ax, ay, yaw) == pytest.approx(abs(turn) / 0.5)
    assert routes.depart_s(DEPART, edges, ax, ay, yaw) == pytest.approx(0.5 + abs(turn))


def test_the_turn_takes_the_short_way_around():
    edges = first_edge()
    (ax, ay), (bx, by) = start_of(edges)
    facing = routes.heading((ax, ay), (bx, by))
    over = facing - math.pi + 0.1  # 같은 방향을 2π 바꿔 적은 값과 같아야 한다
    assert routes.depart_s(DEPART, edges, ax, ay, over) == pytest.approx(
        routes.depart_s(DEPART, edges, ax, ay, over + math.tau))


def test_no_depart_time_once_the_robot_is_away_from_the_start():
    edges = first_edge()
    (ax, ay), _ = start_of(edges)
    far = ax + P.nav_goal_tolerance_m + 0.01
    assert routes.depart_s(DEPART, edges, far, ay, 0.0) == 0.0
    assert routes.depart_s(DEPART, edges, ax + P.nav_goal_tolerance_m * 0.5, ay, 0.0) > 0.0


def test_depart_time_for_no_edges_is_zero():
    assert routes.depart_s(DEPART, [], 0.0, 0.0, 0.0) == 0.0


def test_depart_time_works_on_a_fixed_path_edge():
    edges = shortest_path(V7, "Q2", "W")
    (ax, ay), (bx, by) = start_of(edges)
    facing = routes.heading((ax, ay), (bx, by))
    assert routes.depart_s(DEPART, edges, ax, ay, facing + 0.4) == pytest.approx(0.5 + 0.4)


def test_the_depart_values_do_not_touch_the_other_eta_parts():
    run = shortest_path(V7, "E-1", "Q1")
    assert routes.left_s(DEPART, run, 0.6, 0.24) == routes.left_s(P, run, 0.6, 0.24)
    assert routes.travel_s(DEPART, run) == routes.travel_s(P, run)
    assert routes.nav_end_s(DEPART, V7, run, 2, 0.6, 0.24, 0.0, PASS) == routes.nav_end_s(
        P, V7, run, 2, 0.6, 0.24, 0.0, PASS)


# ---- 출발 값 검사 ----

@pytest.mark.parametrize("key", ["eta_depart_s", "eta_depart_turn_rps"])
@pytest.mark.parametrize("value", [0.0, 0.5, 2, 3.0])
def test_a_depart_value_of_zero_or_more_is_taken(key, value):
    assert getattr(replace(P, **{key: value}), key) == value


@pytest.mark.parametrize("key", ["eta_depart_s", "eta_depart_turn_rps"])
@pytest.mark.parametrize("value", [-0.1, -1.0, math.nan, math.inf, True, "0.5", None])
def test_a_bad_depart_value_is_refused(key, value):
    with pytest.raises(ValueError, match=key):
        replace(P, **{key: value})


@pytest.mark.parametrize(("key", "value"), [("follow_eta_speed_ratio", 0.0), ("follow_eta_speed_ratio", 1.5),
                                            ("follow_eta_speed_ratio", True), ("eta_depart_s", -1.0),
                                            ("eta_depart_turn_rps", math.nan), ("eta_depart_s", "1")])
def test_the_file_check_refuses_a_bad_value(tmp_path, key, value):
    data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
    data[key] = value
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match=key):
        load_params(path)


def test_the_file_takes_set_values(tmp_path):
    data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
    data.update(follow_eta_speed_ratio=0.9, eta_depart_s=0.5, eta_depart_turn_rps=0.9)
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    loaded = load_params(path)
    assert (loaded.follow_eta_speed_ratio, loaded.eta_depart_s, loaded.eta_depart_turn_rps) == (0.9, 0.5, 0.9)
