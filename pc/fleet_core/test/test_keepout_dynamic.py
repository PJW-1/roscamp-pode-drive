"""움직이는 keepout(keepout_dynamic, 12-14).

관제가 로봇마다 쥔 구역을 연 마스크를 내고, Nav2 goal 선이 비어 있고 아무도 곧 쓰지 않는 dock 구역 옆을 지나면
그 구역을 지나가기로 함께 쥔다. 놓기는 지금 규칙(그 Nav2 goal 구간을 끝내고 release_gap 밖). 끄면 지금과 같다.
"""
from dataclasses import replace
from pathlib import Path

import pytest
import yaml
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.keepout import crossed_zones, mask, occupancy, pgm, pgm_size
from fleet_core.traffic.mission import TO_WORK
from zone_harness import Harness

REPO = Path(__file__).resolve().parents[3]
SHIPPED = REPO / "sim" / "fleet_gz_sim" / "maps" / "arena_v7_keepout.yaml"
ORIGIN, RESOLUTION, SIZE = (-0.15, -0.15), 0.01, (228, 129)
M_E, Q2 = (1.645, 0.55), (1.66, 0.15)


def on(**kw):
    return replace(load_params(), keepout_dynamic=True, **kw)


def cell(grid, x, y):
    return grid[int((y - ORIGIN[1]) / RESOLUTION)][int((x - ORIGIN[0]) / RESOLUTION)]


def world(params, starts=None):
    w = Harness(layout="v7", params=params,
                starts=starts or {"pode1": "M_E", "pode2": "P-1", "pode3": "P-2"})
    w.report()
    return w


def granted(w, robot="pode1"):
    return [e.detail for e in w.events if e.code == "ZONE_GRANTED" and e.robot == robot]


def test_the_switch_is_off_in_both_shipped_params():
    assert load_params().keepout_dynamic is False
    real = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params_real.yaml"
    assert load_params(real).keepout_dynamic is False


# ---- 로봇마다 마스크 ----

def test_with_nothing_held_the_mask_is_the_static_one():
    site = load_fleet_map("v7")
    assert mask(site, *SIZE, RESOLUTION, ORIGIN, held=()) == mask(site, *SIZE, RESOLUTION, ORIGIN)
    assert mask(site, *SIZE, RESOLUTION, ORIGIN, held={"HALL"}) == mask(
        site, *SIZE, RESOLUTION, ORIGIN), "a shared zone is open anyway"
    if SHIPPED.exists():
        info = yaml.safe_load(SHIPPED.read_text(encoding="utf-8"))
        shipped = (SHIPPED.parent / info["image"]).read_bytes()
        grid = mask(site, *pgm_size(shipped), info["resolution"], tuple(info["origin"][:2]),
                    held=())
        assert pgm(grid) == shipped


def test_a_held_zone_and_its_pad_are_open_and_the_others_stay_closed():
    site = load_fleet_map("v7")
    closed = mask(site, *SIZE, RESOLUTION, ORIGIN)
    opened = mask(site, *SIZE, RESOLUTION, ORIGIN, held={"HALL", "WORK_DOCK"})
    assert cell(closed, 1.85, 0.41) and not cell(opened, 1.85, 0.41), "inside WORK_DOCK"
    assert cell(closed, 1.75, 0.66) and not cell(opened, 1.75, 0.66), "its pad"
    for x, y in ((1.80, 0.90), (1.00, 0.90), (0.20, 0.90)):  # J_E, EXPRESS, OUT_DOCK
        assert cell(opened, x, y)
    changed = sum(a != b for ra, rb in zip(closed, opened, strict=True)
                  for a, b in zip(ra, rb, strict=True))
    assert 0 < changed <= (0.20 + 0.12) * (0.235 + 0.12) / RESOLUTION ** 2 + 100


def test_the_grid_data_is_100_closed_0_open_from_the_origin_row():
    grid = [[False, True], [True, False], [False, False]]  # 줄은 아래(원점)부터
    assert occupancy(grid) == [0, 100, 100, 0, 0, 0]


# ---- 지나가는 구역 ----

def test_the_line_from_m_e_to_q2_passes_beside_the_work_dock_only():
    site = load_fleet_map("v7")
    assert crossed_zones(site, (M_E, Q2)) == ["WORK_DOCK"]
    assert crossed_zones(site, ((0.8, 0.2), (1.2, 0.2))) == []
    express = site.zones["EXPRESS"].rects[0]
    middle = ((express[0] + express[2]) / 2, express[1] - 0.05)
    assert "EXPRESS" not in crossed_zones(site, (middle, (middle[0] + 0.1, middle[1])))


# ---- 끄면 지금과 같다 ----

def test_off_no_crossing_is_taken():
    w = world(load_params())
    w.run(1.0)
    assert granted(w)[0] == "HALL to Q2"
    assert "WORK_DOCK" not in w.traffic.grants.held_by("pode1")
    m = w.traffic._robots["pode1"]
    edge = w.site.edge("M_E", "Q2")
    assert w.traffic._crossing(m, [edge], []) == []


# ---- 켜면 비어 있는 dock 구역을 지나가기로 쥔다 ----

def test_on_a_free_dock_zone_beside_the_line_is_taken_with_the_edge_and_released_after():
    w = world(on())
    w.step()
    assert granted(w)[0] == "HALL to Q2 (crossing WORK_DOCK)"
    assert w.traffic.grants.holders("WORK_DOCK") == ("pode1",)
    # 다른 로봇에게는 여느 허락과 같다(기다림 · 교착 판단이 본다)
    assert w.traffic.grants.blockers("pode2", ["WORK_DOCK"]) == {"WORK_DOCK": ("pode1",)}
    # 그 Nav2 goal 구간을 가는 동안은 구역에서 release_gap 넘게 떨어져도 쥔다
    bot = w.bots["pode1"]
    assert w.run_until(lambda: bot.y < 0.30, 10.0)
    assert w.traffic.site.distance_to_zone(bot.x, bot.y, "WORK_DOCK") > 0.135
    assert "WORK_DOCK" in w.traffic.grants.held_by("pode1")
    # Q2에 닿아 구간을 끝내면 지금 규칙대로 놓는다
    assert w.run_until(lambda: "WORK_DOCK" not in w.traffic.grants.held_by("pode1"), 10.0)
    assert w.run_until(lambda: w.traffic.robot_view("pode1")["phase"] == "PARKED", 30.0)
    assert "WORK_DOCK" not in w.traffic.grants.held_by("pode1")
    assert granted(w).count("HALL to Q2 (crossing WORK_DOCK)") == 1


def test_on_a_robot_going_to_work_keeps_its_crossing_into_its_own_dock():
    w = world(on())
    w.call("WORK", "pode1")
    assert w.run_until(lambda: "DOCKED" in w.codes("pode1"), 30.0)
    assert granted(w)[0] == "HALL to Q2 (crossing WORK_DOCK)"


@pytest.mark.parametrize("dynamic", [False, True])
def test_a_dock_zone_held_to_dock_is_released_as_today_not_kept_for_the_next_nav_goal(dynamic):
    """12-14 통합 판: O를 떠난 로봇이 OUT_DOCK을 Q2에 닿을 때까지 쥐어 O_X의 다음 로봇이 15 s 더 기다렸다.
    O_OUT -> Q2 Nav2 goal 선이 OUT_DOCK 옆에서 시작해 지나가기 규칙에 걸렸다. 그 규칙은 지나가기로 쥔 구역만 본다."""
    w = world(on() if dynamic else load_params(), starts={"pode1": "O", "pode2": "P-1", "pode3": "P-2"})
    assert "OUT_DOCK" in w.traffic.grants.held_by("pode1")
    w.call("WORK", "pode1")
    bot = w.bots["pode1"]
    assert w.run_until(lambda: "OUT_DOCK" not in w.traffic.grants.held_by("pode1"), 60.0)
    # 놓는 때는 Q2로 가는 Nav2 goal 구간 앞쪽(아래 통로 서쪽)이다
    assert bot.x < 1.0, (bot.x, bot.y)
    assert not any("crossing" in d for d in granted(w))


# ---- 쥔 로봇이 있거나 곧 쓸 로봇이 있으면 지나가기 없이 지금처럼 ----

def _ask(w, robot="pode1"):
    m = w.traffic._robots[robot]
    return w.traffic._crossing(m, [w.site.edge("M_E", "Q2")], ["HALL"])


def test_on_a_held_dock_zone_is_not_taken():
    w = world(on(), starts={"pode1": "M_E", "pode2": "W", "pode3": "P-2"})
    assert "WORK_DOCK" in w.traffic.grants.held_by("pode2")
    assert _ask(w) == []


def test_on_a_robot_going_to_the_station_or_queued_for_it_stops_the_crossing():
    w = world(on())
    assert _ask(w) == ["WORK_DOCK"]
    other = w.traffic._robots["pode2"]
    other.phase, other.dest = TO_WORK, "WORK"
    assert _ask(w) == []


def test_on_an_open_work_call_or_another_route_through_the_zone_stops_the_crossing():
    w = world(on())
    w.traffic._open_calls.append(99)
    assert _ask(w) == []
    w.traffic._open_calls.clear()
    other = w.traffic._robots["pode2"]
    other.route = type("R", (), {"edges": [w.site.edge("Q1", "W")], "done": 0})()
    assert _ask(w) == []


def test_on_a_robot_waiting_for_the_zone_stops_the_crossing():
    w = world(on())
    w.traffic.grants.note_waiting("pode2", ["WORK_DOCK"])
    assert _ask(w) == []


@pytest.mark.parametrize("held", [True, False])
def test_on_a_refused_crossing_does_not_hold_up_the_robot(held):
    starts = {"pode1": "M_E", "pode2": "W" if held else "P-1", "pode3": "P-2"}
    w = world(on(), starts=starts)
    if not held:
        w.traffic.grants.note_waiting("pode2", ["WORK_DOCK"])
    w.step()
    assert granted(w)[0] == "HALL to Q2"
    assert "WORK_DOCK" not in w.traffic.grants.held_by("pode1")


def test_a_cleaner_never_takes_a_crossing():
    w = Harness(layout="v7", params=on(), starts={"pode1": "M_E", "pode2": "P-1", "pode3": "P-2"})
    w.traffic._cleaners["pode1"] = object()
    assert _ask(w) == []
