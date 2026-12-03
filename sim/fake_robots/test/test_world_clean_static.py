"""머리 없는 세계로 보는 청소 로봇 정적 장애물 관제 처리(TT-75, 기준 H2 · H4 꼴, 짧은 판).

가짜 로봇은 앞 0.10 m에서 스스로 서고 1 s 뒤 BLOCKED를 보고한다. 그래서 관제 처리만 본다.
"""
from __future__ import annotations

import math
import re

from fake_robots.world import Obstacle, Slip, ZoneWorld

CLEANER = "pode3"
BOX = (1.413, 0.638)  # 기준 0절 통로 줄 상자(줄 6 가운데)
AT = re.compile(r"at \(([-\d.]+), ([-\d.]+)\)")


def _run(overrides, injections=(), limit=900.0, stop_on=("CLEAN_LAP_DONE",)):
    w = ZoneWorld(layout="v7", seed=1, robots={CLEANER: "P-1"}, orders=[], cleaners=(CLEANER,),
                  overrides={"clean_max_laps": 1, **overrides}, injections=injections)
    while w.t < limit:
        w.step()
        if any(e.code in stop_on for _, e in w.events):
            break
    return w


def _events(w, code):
    return [(t, e) for t, e in w.events if e.code == code and e.robot == CLEANER]


def _lines(w, code):
    return {int(m.group(1)) for _, e in _events(w, code)
            if (m := re.match(r"line (\d+)", e.detail))}


def test_on_a_box_on_line_six_is_waited_for_deferred_and_reported():
    w = _run({"clean_static_obstacle": True}, [Obstacle(*BOX, radius=0.04)])
    assert _events(w, "CLEAN_LAP_DONE"), "the first lap did not end"
    notes = _events(w, "CLEAN_OBSTACLE")
    assert notes
    for _, e in notes:
        x, y = map(float, AT.search(e.detail).groups())
        assert math.dist((x, y), BOX) <= 0.04 + 0.10, e.detail
    assert 6 in _lines(w, "CLEAN_LINE_DEFERRED") | _lines(w, "CLEAN_LINE_SKIPPED")
    done = _lines(w, "CLEAN_LINE_DONE")
    assert set(range(6)) | set(range(8, 14)) <= done
    assert 6 not in done
    assert not _events(w, "CLEAN_STUCK")
    assert not _events(w, "CLEAN_DETOUR")
    # 기다림: BLOCKED_WAIT에서 그 줄의 미룸까지 10 s 넘게
    first = notes[0][0]
    waits = [t for t, _ in _events(w, "BLOCKED_WAIT") if t <= first]
    assert waits and first - waits[-1] >= 10.0 - 0.15


def test_off_the_same_box_is_detoured_as_before():
    w = _run({}, [Obstacle(*BOX, radius=0.04)])
    assert not _events(w, "CLEAN_OBSTACLE")
    assert _events(w, "CLEAN_DETOUR") or _lines(w, "CLEAN_LINE_DEFERRED")


def test_on_no_progress_stops_the_cleaner_for_the_operator():
    w = _run({"clean_static_obstacle": True}, [Slip(CLEANER, 60.0)], limit=200.0,
             stop_on=())
    notes = _events(w, "CLEAN_NO_PROGRESS")
    assert len(notes) == 1
    t0 = notes[0][0]
    assert not [e for t, e in _events(w, "CLEAN_SENT") if t > t0]
    assert not [e for t, e in w.events if t > t0 and e.robot == CLEANER
                and e.code in ("CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE", "CLEAN_LINE_DEFERRED")]
