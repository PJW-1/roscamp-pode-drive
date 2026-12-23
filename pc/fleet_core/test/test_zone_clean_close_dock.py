"""clean_close_skip_dock: 도킹 중인 운반 로봇은 '다가오는 로봇'으로 보지 않는다.

12-23 실물 4단계(results/2026-12-23/real_1223/result.md 3.3): 도크 앞 자리에서 마커에 맞추던 운반 로봇의 자세가
조금씩 바뀌어 다가옴으로 보였고, 여유 3 cm 때문에 그 판단이 풀리지 않아 청소 로봇이 10 s 뒤 줄을 끊고 집으로 갔다.
거리로 보는 다른 검사(앞길에 로봇이 있음)는 그대로 둔다.
"""
from __future__ import annotations

from dataclasses import replace

import pytest
from fleet_core.common.commands import EventOut
from fleet_core.common.params import load_params
from fleet_core.traffic.mission import DOCK
from fleet_core.traffic.zone.robots import Dispatch, Goal
from test_zone_cleaning import CLEANER_NAME, World


def _scene(on, kind=DOCK, on_pose=True):
    """줄을 닦는 청소 로봇 옆 0.29 m에 운반 로봇 pode1이 선다. kind: pode1이 지금 하는 goal의 종류."""
    w = World({"pode1": "P-2", CLEANER_NAME: "P-1"},
              replace(load_params(), clean_close_skip_dock=on, clean_close_on_pose=on_pose,
                      clean_close_margin_m=0.03 if on_pose else 0.0))
    k, a, b, line = w.to_line()
    m = w.t._robots["pode1"]
    here = w.at(a, b, 0.1)
    w.pos[CLEANER_NAME] = here
    m.goal = Goal(kind, 999, 0, "", "" if kind == DOCK else "nav_goal")
    m.phase, m.dest, m.dispatch = "TO_WORK", w.t._work, Dispatch(77, w.t._work)
    sign = 1.0 if here[1] < 0.4 else -1.0
    w.pos["pode1"] = (here[0], here[1] + sign * 0.29)
    w.step()
    return w, here, sign


def _jitter(w, here, sign, seconds):
    """pode1의 자세가 0.2 s마다 1 cm 안에서 흔들린다(실물에서 마커에 맞추는 동안의 모양)."""
    w.out.clear()
    for n in range(round(seconds / 0.1)):
        if n % 2 == 0:
            w.pos["pode1"] = (here[0], here[1] + sign * (0.28 if n % 4 == 0 else 0.29))
        w.step()
    return [o.code for o in w.out if isinstance(o, EventOut) and o.robot == CLEANER_NAME]


def test_off_is_the_default():
    assert load_params().clean_close_skip_dock is False


def test_off_reproduces_the_lap_cut_short_by_a_docking_robot():
    w, here, sign = _scene(False)
    assert w.t._clean_meeting(w.t._robots[CLEANER_NAME], w.job)[1].startswith("pode1 closes in")
    assert "CLEAN_HOME" in _jitter(w, here, sign, 12.0)


def test_on_keeps_cleaning_beside_a_docking_robot():
    w, here, sign = _scene(True)
    goal = w.job.goal_id
    codes = _jitter(w, here, sign, 12.0)
    assert "CLEAN_YIELD" not in codes and "CLEAN_HOME" not in codes
    assert goal is not None and w.job.goal_id == goal  # 보낸 줄을 거두지 않았다


@pytest.mark.parametrize("on_pose", [False, True])
def test_on_still_stops_for_a_driving_robot(on_pose):
    w, here, sign = _scene(True, kind="move", on_pose=on_pose)
    t, c = w.t, w.t._robots[CLEANER_NAME]
    w.now += 0.1
    w.pos["pode1"] = (here[0], here[1] + sign * 0.27)
    w.report("pode1")
    assert "closes in" in t._clean_meeting(c, w.job)[1]


@pytest.mark.parametrize("on_pose", [False, True])
def test_on_lets_go_of_a_closing_verdict_when_the_robot_starts_docking(on_pose):
    """달려와 다가오던 로봇이 도킹을 시작하면, 새 자세가 없어도 그 차례에 다가옴이 풀린다."""
    w, here, sign = _scene(True, kind="move", on_pose=on_pose)
    t, c, m = w.t, w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    w.now += 0.1
    w.pos["pode1"] = (here[0], here[1] + sign * 0.27)
    w.report("pode1")
    assert t._clean_meeting(c, w.job)[0] is m
    m.goal = Goal(DOCK, 1000)
    w.now += 0.1
    assert t._clean_meeting(c, w.job)[0] is None


def test_on_a_robot_that_leaves_the_dock_front_is_closing_again():
    """도킹이 끝나고 달리기 시작하면 다음 새 자세부터 전처럼 본다."""
    w, here, sign = _scene(True)
    t, c, m = w.t, w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    m.goal = Goal("move", 1001, 0, "", "nav_goal")
    w.now += 0.1
    w.pos["pode1"] = (here[0], here[1] + sign * 0.26)
    w.report("pode1")
    assert "closes in" in t._clean_meeting(c, w.job)[1]


@pytest.mark.parametrize("share", [False, True])
def test_on_still_stops_when_the_docking_robot_is_on_the_way(share):
    """도킹 중이어도 남은 줄 위에 있으면 선다(거리 검사는 그대로)."""
    w, here, sign = _scene(True)
    w.t.params = w.params = replace(w.params, clean_share=share)
    t, c = w.t, w.t._robots[CLEANER_NAME]
    end = w.job.leg.points[-1]
    d = max(abs(end[0] - here[0]), abs(end[1] - here[1]))
    w.now += 0.1
    w.pos["pode1"] = tuple(p + (q - p) * min(1.0, 0.25 / d) for p, q in zip(here, end, strict=True))
    w.report("pode1")
    other, why = t._clean_meeting(c, w.job)
    assert other is t._robots["pode1"] and "closes in" not in why
