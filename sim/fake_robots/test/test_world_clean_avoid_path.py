"""clean_avoid_path_check 헤드리스: 돌아가는 다리를 보내기 전에 가짜 planner가 준 길로 몸 + 여유를 본다.

test_world_clean_avoid와 같은 v7 가짜 세계(청소 로봇 혼자, 물체를 비용 지도 치명 칸으로 1 s마다 넣음)에서
물체를 둔다. 서쪽 넓은 곳 줄 3 물체(test_world_clean_avoid와 같은 자리)는 가짜 planner(다른 로봇 · 물체를
피하는 A*)가 준 길을 따라 돌아간다. 줄 0 위 S1 상자 자리 물체는 남쪽 길(Gazebo s1b_1에서 Nav2가 짠 쪽)을
받으면 남쪽 주차 칸 사이 금지 구역에 닿아 건너뛴다.
"""
from __future__ import annotations

import pytest
from fake_robots.world import Obstacle
from fake_robots.world.world import ZoneWorld
from fleet_core.common.commands import MoveCmd, PlanPathCmd
from test_world_clean_avoid import _costmap

CLEANER = "pode3"
WEST = Obstacle(0.35, 0.5875, 0.05)  # 줄 3(y 0.5875) 위, test_world_clean_avoid와 같은 자리
S1 = Obstacle(0.40, 0.28, 0.04)  # 줄 0(y 0.3125) 위, test_zone_clean_avoid의 S1_BOX 자리


def _south(robot, start, goal):
    return [start, (start[0] + 0.10, 0.21), (goal[0], 0.21), goal]


def _run(obstacle, planner=None, until_s=700.0, **over):
    w = ZoneWorld(layout="v7", seed=1, robots={CLEANER: "P-1"}, cleaners=(CLEANER,), orders=[],
                  injections=[obstacle], overrides={"clean_avoid": True,
                                                   "clean_avoid_path_check": True, **over})
    w.fake_planner = planner
    feed_at = 0.0
    while w.t < until_s and not any(e.code == "CLEAN_LAP_DONE" for _, e in w.events):
        if w.t >= feed_at:
            w.manager.on_costmap(CLEANER, *_costmap(w, [obstacle]))
            feed_at = w.t + 1.0
        w.step()
    return w


def _mine(w):
    return [e for _, e in w.events if e.robot == CLEANER]


@pytest.fixture(scope="module")
def west():
    return _run(WEST)


def test_a_clear_planned_path_is_followed_around_the_object(west):
    w = west
    mine = _mine(w)
    codes = [e.code for e in mine]
    assert "CLEAN_AVOID_STOP" in codes and "CLEAN_AVOID_PLAN" in codes
    around = [e for e in mine if e.code == "CLEAN_AVOID_AROUND"]
    # 물체는 줄 3 위에 있고 줄 2 몸 자리에도 든다: 먼저 만난 줄에서 묻고 돌아간다
    assert around and around[0].detail.split(":")[0] in ("line 2", "line 3")
    assert all("along the planned path" in e.detail for e in around)
    line = around[0].detail.split(":")[0].split()[1]
    # 관제가 planner에 묻고, 받은 길을 따라가는 다리(follow_path)로 보냈다
    asks = [c for _, c in w.commands if isinstance(c, PlanPathCmd)]
    assert asks and asks[0].robot == CLEANER
    legs = [c for _, c in w.commands
            if isinstance(c, MoveCmd) and c.target_id == f"clean_detour_{line}"]
    assert legs and all(leg.mode == "follow_path" and len(leg.path) >= 3 for leg in legs)
    assert "CLEAN_LAP_DONE" in codes and "CLEAN_STUCK" not in codes
    assert not w.violations


def test_a_planned_path_into_the_keepout_is_skipped_and_the_lap_ends():
    w = _run(S1, _south)
    mine = _mine(w)
    codes = [e.code for e in mine]
    assert "CLEAN_AVOID_PLAN" in codes
    assert not [e for e in mine if e.code == "CLEAN_AVOID_AROUND" and e.detail.startswith("line 0:")]
    gaps = [e for e in mine if e.code == "CLEAN_AVOID_GAP" and e.detail.startswith("line 0 ")]
    assert gaps and "the planned path touches the keepout (0.19, 0.0, 0.31, 0.2)" in gaps[0].detail
    assert not [c for _, c in w.commands if isinstance(c, MoveCmd)
                and c.target_id == "clean_detour_0"]
    assert "CLEAN_LAP_DONE" in codes and "CLEAN_STUCK" not in codes
    assert not w.violations
