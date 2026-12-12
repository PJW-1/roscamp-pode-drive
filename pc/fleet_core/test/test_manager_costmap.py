"""clean_avoid 비용 지도 입력: FleetManager가 기록하고 교통 층에 치명 칸 지도로 넘긴다."""
from __future__ import annotations

import json
from dataclasses import replace

from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.manager import FleetManager


def test_costmap_is_recorded_and_reaches_the_cleaner_traffic():
    lines = []
    now = [5.0]
    site = load_fleet_map("v7")
    fm = FleetManager(site, replace(load_params(), clean_avoid=True), ["pode3"], lambda: now[0],
                      ["pode3"])
    fm.record_to(lines.append)
    fm.on_costmap("pode3", 0.01, -0.15, -0.15, 10, 5, [[0, 3], [12, 2]])
    lm = fm.traffic.__dict__["_avoid_maps"]["pode3"]
    assert lm.cells == frozenset({0, 1, 2, 12, 13}) and lm.at == 5.0
    rec = json.loads(lines[-1])
    assert rec["in"] == "on_costmap" and rec["args"][0] == "pode3"


def test_a_costmap_for_an_unknown_robot_is_refused():
    fm = FleetManager(load_fleet_map("v7"), replace(load_params(), clean_avoid=True), ["pode3"],
                      lambda: 0.0, ["pode3"])
    fm.on_costmap("nobody", 0.01, 0.0, 0.0, 1, 1, [])
    assert "_avoid_maps" not in fm.traffic.__dict__
