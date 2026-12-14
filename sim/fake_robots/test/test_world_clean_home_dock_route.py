"""clean_route_legs와 clean_home_dock을 같이 켜면: 경로 다리로 집 칸 입구(E-1)에 와서 마커 쪽을 보고 선 채 Dock P-1을 부른다.

12-14 통합 판 준비에서 두 스위치를 합치자, 경로 다리가 E-1 노드 방향(북쪽)으로 서서 Dock P-1이 두 번 실패하고
후진 다리로 들어갔다. 운반 로봇 주차처럼 경로 끝 방향을 집 앞 자리의 마커 쪽으로 둔다.
"""
from __future__ import annotations

import math

import pytest
from fake_robots.world.world import ZoneWorld

ROBOTS = {"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"}
CLEANER = "pode3"
BASE = {"clean_max_laps": 1, "dock_front": True, "clean_home_dock": True}


def _lap(extra: dict, seed: int):
    w = ZoneWorld(layout="v7", seed=seed, robots=ROBOTS, cleaners=(CLEANER,), overrides={**BASE, **extra})
    facing = []
    while w.t < 600:
        before = len(w.events)
        w.step()
        r = w.robots[CLEANER]
        for _, e in w.events[before:]:
            if e.robot == CLEANER and e.code == "CLEAN_SENT" and "bay_in" in e.detail:
                facing.append(math.degrees(r.yaw))
            if e.robot == CLEANER and e.code == "CLEAN_LAP_DONE":
                codes = [x.code for _, x in w.events if x.robot == CLEANER]
                return codes, facing, w.robots[CLEANER]
    pytest.fail("청소 바퀴가 끝나지 않았다")


@pytest.mark.parametrize("seed", [1, 3])
def test_route_legs_home_docks_facing_the_marker(seed):
    codes, facing, r = _lap({"clean_route_legs": True}, seed)
    assert "CLEAN_HOME_DOCK_FAILED" not in codes
    assert "CLEAN_HOME_DOCK_FALLBACK" not in codes
    assert facing and all(abs(math.remainder(math.radians(f) + math.pi / 2, math.tau)) < math.radians(15) for f in facing)
    assert math.dist((r.x, r.y), (0.12, 0.103)) < 0.05


def test_back_leg_home_dock_unchanged():
    codes, facing, _ = _lap({"clean_route_legs": False}, 1)
    assert "CLEAN_HOME_DOCK_FAILED" not in codes
    assert facing and all(abs(math.remainder(math.radians(f) + math.pi / 2, math.tau)) < math.radians(15) for f in facing)


# 12-14 통합 판 설정(두 바퀴, ② 켬, clean_avoid · dock_exit_replan 켬): 바퀴를 막 시작해 입구 둘레(0.15 m 안)에서
# 집으로 돌아갈 때, 입구에 바로 서지 않고 북쪽을 본 채 Dock P-1을 보내 두 번 실패했다(seed 2 · 4, I4_COMMAND)
FULL = {"clean_max_laps": 2, "clean_route_legs": True, "clean_skip_parked": True,
        "clean_avoid": True, "dock_exit_replan": True}


@pytest.mark.parametrize("seed", [2, 4])
def test_route_legs_home_dock_from_near_the_entry_stands_on_it_first(seed):
    w = ZoneWorld(layout="v7", seed=seed, robots={"pode1": "P-2", "pode2": "P-1", "pode3": "P-3"},
                  cleaners=("pode2",), overrides={**BASE, **FULL})
    while w.t < 900:
        w.step()
        if sum(1 for _, e in w.events if e.robot == "pode2" and e.code == "CLEAN_LAP_DONE") >= 2:
            break
    codes = [e.code for _, e in w.events if e.robot == "pode2"]
    assert codes.count("CLEAN_LAP_DONE") == 2
    assert "CLEAN_HOME_DOCK_FAILED" not in codes
    assert not w.violations, w.violations
