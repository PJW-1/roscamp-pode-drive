"""agent_recovery 카메라 추적 입력: FleetManager가 기록하고 교통 층(agent_tracks)에 넘긴다. 끄면 받지 않는다."""
from __future__ import annotations

import json
from dataclasses import replace

from fleet_core.agent_recovery.view import people_near
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.manager import FleetManager

TRACKS = {"stamp": 1.0, "frame": "map", "valid": True,
          "tracks": [{"id": 3, "kind": "person", "x": 1.2, "y": 0.89, "vx": 0.0, "vy": 0.0, "speed": 0.0,
                      "x2": 1.2, "y2": 0.89, "valid": True, "age_s": 0.1, "samples": 9}]}


def manager(on: bool, now):
    params = replace(load_params(), agent_recovery=on, agent_memory_path="")
    return FleetManager(load_fleet_map("d2"), params, ["pode1", "pode2"], lambda: now[0], [])


def test_tracks_are_recorded_and_reach_the_agent_view():
    lines, now = [], [5.0]
    fm = manager(True, now)
    fm.record_to(lines.append)
    fm.on_vision_tracks("pode1", json.dumps(TRACKS))
    at, data = fm.traffic._agent_book().tracks["pode1"]
    assert at == 5.0 and data == TRACKS
    rec = json.loads(lines[-1])
    assert rec["in"] == "on_vision_tracks" and rec["args"][0] == "pode1"
    (seen,) = people_near((1.0, 0.89, 0.0), fm.traffic._agent_book().tracks, 5.2)
    assert seen["valid"] and seen["in_way_now"]
    fm.traffic.close_agent()


def test_bad_tracks_are_dropped_without_an_exception():
    fm = manager(True, [0.0])
    for bad in ("{not json", "[1, 2]", json.dumps({"frame": "map", "tracks": 7})):
        fm.on_vision_tracks("pode1", bad)
    fm.on_vision_tracks("nobody", json.dumps(TRACKS))
    book = fm.traffic._agent_book()
    assert "nobody" not in book.tracks
    assert people_near((1.0, 0.89, 0.0), book.tracks, 0.1) == ()
    fm.traffic.close_agent()


def test_a_track_with_bad_fields_is_skipped_by_the_view():
    data = {"frame": "map", "valid": True,
            "tracks": ["x", {"kind": "person", "x": 1.1, "y": 0.9, "age_s": "old"}, dict(TRACKS["tracks"][0])]}
    got = people_near((1.0, 0.89, 0.0), {"pode1": (0.0, data)}, 0.1)
    assert len(got) == 1 and got[0]["x"] == 1.2


def test_with_the_agent_off_tracks_are_not_taken():
    fm = manager(False, [0.0])
    fm.on_vision_tracks("pode1", json.dumps(TRACKS))
    assert "_agent" not in "".join(fm.traffic.__dict__)
