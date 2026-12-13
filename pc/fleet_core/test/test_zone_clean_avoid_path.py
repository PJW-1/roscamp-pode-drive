"""clean_avoid_path_check: 돌아가는 다리를 보내기 전에 청소 로봇 planner가 짠 길로 몸 + 여유를 본다.

곧은 띠 검사 대신 ComputePathToPose가 준 길 위 자세마다 몸 다각형(coverage.FOOTPRINT) + 여유
(clean_avoid_path_margin_m)가 fleet map 금지 사각형이나 비용 지도 치명 칸에 닿는지 본다.
닿지 않으면 그 길을 따라가는 다리(follow_path)로 보내고, 닿거나 planner가 실패 · 늦으면 건너뛴다.
교통 층(ZoneTraffic)만 v7 지도로 세우고 planner 답은 손으로 넣는다(test_zone_clean_avoid와 같은 World).
"""
from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import EventOut, MoveCmd, PlanPathCmd
from fleet_core.common.params import DEFAULT_PARAMS, load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.manager import FleetManager
from fleet_core.traffic.zone.clean_avoid import path_poses, path_touch
from test_zone_clean_avoid import S1_BOX, S2_CART, _codes, _feed, _gap_event, _stop_on
from test_zone_cleaning import CLEANER_NAME, World

KEEPOUT_S1 = (0.19, 0.0, 0.31, 0.2)  # 줄 0 남쪽 주차 칸 사이 금지 구역(s1b_1에서 몸 모서리가 4.6 mm 든 곳)


def _world(**over):
    return World(params=replace(load_params(), clean_avoid=True, clean_avoid_path_check=True,
                                **over))


def _asks(w):
    return [o for o in w.out if isinstance(o, PlanPathCmd)]


def _answer(w, points, reason=""):
    ask = _asks(w)[-1]
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id, points, reason)
    w.step()
    return ask


def _s1_north(w):
    """줄 0 시작에서 S1 상자 북쪽(y 0.43)으로 돌아 복귀점에 닿는 길."""
    ask = _asks(w)[-1]
    here = w.pos[CLEANER_NAME]
    return [here, (here[0] + 0.10, 0.43), (ask.x, 0.43), (ask.x, ask.y)]


def _s1_south(w):
    """같은 자리에서 상자 남쪽(y 0.21)으로 도는 길: 몸 + 여유가 주차 칸 사이 금지 구역에 든다."""
    ask = _asks(w)[-1]
    here = w.pos[CLEANER_NAME]
    return [here, (here[0] + 0.10, 0.21), (ask.x, 0.21), (ask.x, ask.y)]


# ---- 몸 다각형 + 여유 검사(순수 함수) ----
def test_the_margin_boundary_is_three_centimetres_in_front_of_the_body():
    # 몸 앞 변은 x 0.040(y -0.021 ~ 0.021). 그 앞 0.03 안이면 닿고, 넘으면 닿지 않는다
    pose = [(0.0, 0.0, 0.0)]
    for gap, touches in ((0.029, True), (0.030, True), (0.031, False)):
        rect = (0.040 + gap, -0.01, 0.30, 0.01)
        assert bool(path_touch(pose, [rect], None, 0.03)) == touches, gap
    # 돌린 몸: 북쪽을 보면 앞 변이 y 0.040
    assert path_touch([(0.0, 0.0, math.pi / 2)], [(-0.01, 0.069, 0.01, 0.2)], None, 0.03)
    assert not path_touch([(0.0, 0.0, math.pi / 2)], [(-0.01, 0.071, 0.01, 0.2)], None, 0.03)


def test_a_rect_inside_the_body_touches():
    assert path_touch([(1.0, 1.0, 0.3)], [(0.99, 0.99, 1.01, 1.01)], None, 0.0)


def test_path_poses_turn_in_place_at_both_ends_and_walk_in_small_steps():
    poses = path_poses([(0.0, 0.0), (0.10, 0.0), (0.10, 0.10)], math.pi, math.pi / 2)
    assert poses[0] == pytest.approx((0.0, 0.0, math.pi))
    assert poses[-1] == pytest.approx((0.10, 0.10, math.pi / 2))
    # 처음 제자리 돌기: 같은 자리에서 방향만 바뀐다
    assert any(p[:2] == pytest.approx((0.0, 0.0)) and 0.1 < abs(p[2]) < 3.0 for p in poses)
    assert max(math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:], strict=False)) <= 0.01 + 1e-9


# ---- 길이 닿지 않으면 그 길을 따라가는 다리로 보낸다 ----
def test_a_clear_planned_path_is_sent_as_a_follow_path_leg():
    w = _world()
    a, b = _stop_on(w, 0, S1_BOX)
    codes = _codes(w)
    # 띠 검사(0.185)는 줄 0을 거절하지만, 길 검사는 띠를 보지 않고 planner에 묻는다
    assert "CLEAN_AVOID_STOP" in codes and "CLEAN_AVOID_PLAN" in codes
    assert "CLEAN_AVOID_GAP" not in codes and "CLEAN_AVOID_AROUND" not in codes
    ask = _asks(w)[-1]
    assert ask.robot == CLEANER_NAME and abs(ask.y - a[1]) < 1e-6 and ask.x > S1_BOX[2]
    assert ask.yaw == pytest.approx(0.0)
    # 묻는 동안은 아무 goal도 보내지 않고 선 자리에 서 있다
    moves = len(w.moves())
    w.step()
    assert len(w.moves()) == moves
    path = _s1_north(w)
    _answer(w, path)
    assert "CLEAN_AVOID_AROUND" in _codes(w)
    leg = w.moves()[-1]
    assert leg.mode == "follow_path" and leg.target_id == "clean_detour_0"
    assert [p[:2] for p in leg.path][-1] == pytest.approx(path[-1])
    assert any(p[:2] == pytest.approx((ask.x, 0.43)) for p in leg.path)
    assert leg.path[-1][2] == pytest.approx(0.0)
    d = w.job.detour
    assert d is not None and d.avoid and d.line == 0
    # 따라간 뒤 복귀점에서 줄을 잇는다(복귀점이 줄 끝이면 줄을 끝낸다)
    w.pos[CLEANER_NAME] = (ask.x, ask.y)
    w.step()
    w.finish(leg.goal_id)
    w.step()
    assert "CLEAN_DETOUR_FAILED" not in _codes(w) and w.job.detour is None
    if math.dist((ask.x, ask.y), b) <= 1e-3:
        assert 0 in w.job.done
    else:
        again = w.moves("follow_path")[-1]
        assert again.target_id == "clean_line_0"
        assert math.dist(again.path[0][:2], (ask.x, ask.y)) < 0.05


# ---- 닿으면 건너뛴다 ----
def test_a_path_into_the_parking_keepout_is_skipped():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    _answer(w, _s1_south(w))
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes and not w.moves("nav_goal")
    gap = _gap_event(w)
    assert f"the planned path touches the keepout {KEEPOUT_S1}" in gap.detail
    assert 0 not in w.job.queue and w.job.detour is None
    assert w.job.avoid_gaps and w.job.avoid_gaps[0][0] == 0


def test_a_path_through_a_lethal_cell_is_skipped():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    # 줄 위를 곧게 지나 상자를 뚫는 길
    _answer(w, [w.pos[CLEANER_NAME], (ask.x, ask.y)])
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes
    assert "the planned path touches a lethal cell at" in _gap_event(w).detail


# ---- planner가 실패하거나 늦으면 건너뛴다 ----
def test_a_planner_failure_skips_the_rest_of_the_line():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    _answer(w, [], "ABORTED")
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert "the planner gave no path (ABORTED)" in _gap_event(w).detail


def test_no_answer_in_time_skips_and_a_late_answer_is_dropped():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    limit = w.params.clean_avoid_path_timeout_s
    started = w.now
    while w.now - started < limit - 0.15:
        w.step()
        assert "CLEAN_AVOID_GAP" not in _codes(w)
    for _ in range(3):
        w.step()
    assert f"the planner did not answer in {limit:g} s" in _gap_event(w).detail
    sent = len(w.moves())
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id, _s1_north(w), "")
    w.step()
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert all(m.target_id != "clean_detour_0" for m in w.moves()[sent:])


def test_an_answer_for_another_request_is_ignored():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id + 1000, _s1_north(w), "")
    w.step()
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes and "CLEAN_AVOID_GAP" not in codes
    assert w.job.avoid_plan is not None


def test_another_leg_sent_while_asking_drops_the_ask_as_a_gap():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    m, job = w.t._robots[CLEANER_NAME], w.job
    leg = w.t._line_leg(m, job, job.queue[0])
    w.t._clean_send(m, job, leg)
    w.out += w.t.take_output()
    assert job.avoid_plan is None
    assert "was sent while asking the planner" in _gap_event(w).detail
    assert job.avoid_gaps and job.avoid_gaps[0][0] == 0


def test_an_old_costmap_at_answer_time_skips():
    w = _world()
    _stop_on(w, 0, S1_BOX)
    # 답을 볼 때 비용 지도가 clean_avoid_map_age_s보다 오래됐다
    _feed(w, [S1_BOX], at=w.now - w.params.clean_avoid_map_age_s - 0.5)
    _answer(w, _s1_north(w))
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert "no fresh costmap" in _gap_event(w).detail


# ---- 스위치를 끄면 지금과 같다 ----
def test_off_by_default_in_both_profiles():
    for path in (DEFAULT_PARAMS, DEFAULT_PARAMS.with_name("fleet_params_real.yaml")):
        assert load_params(path).clean_avoid_path_check is False


def test_switched_off_keeps_the_strip_check_and_asks_no_planner():
    # 줄 0: 띠 검사가 거절한다(지금 그대로)
    w = World(params=replace(load_params(), clean_avoid=True))
    _stop_on(w, 0, S1_BOX)
    assert not _asks(w)
    assert "CLEAN_AVOID_PLAN" not in _codes(w)
    assert "the detour strip touches the keepout (0.19, 0.0, 0.31, 0.2)" in _gap_event(w).detail
    # 줄 6(반폭을 좁히면 띠 검사가 지나는 곳): Nav2 goal로 보낸다(지금 그대로)
    w = World(params=replace(load_params(), clean_avoid=True, clean_avoid_detour_half_m=0.115))
    _stop_on(w, 6, S2_CART)
    assert not _asks(w)
    assert "CLEAN_AVOID_AROUND" in _codes(w) and w.moves("nav_goal")


def test_the_path_check_does_nothing_while_clean_avoid_is_off():
    w = World(params=replace(load_params(), clean_avoid_path_check=True))
    _stop_on(w, 6, S2_CART)
    assert not _asks(w)
    assert not any(c.startswith("CLEAN_AVOID") for c in _codes(w))


def test_the_retry_line_still_gives_up_without_asking():
    # 바퀴 끝 다시 시도 줄에서 또 막히면 묻지 않고 CLEAN_SKIPPED(지금 흐름 그대로)
    w = _world()
    _stop_on(w, 0, S1_BOX)
    _answer(w, _s1_south(w))
    job = w.job
    job.queue, job.waiting = [], []
    w.t._cancel_goal(w.t._robots[CLEANER_NAME])
    job.goal_id, job.leg = None, None
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    idx = job.leg.line
    assert idx in job.avoid_retry
    asked = len(_asks(w))
    w.pos[CLEANER_NAME] = job.avoid_retry[idx][1]
    w.state[CLEANER_NAME] = "MOVING"
    _feed(w, [S1_BOX])
    w.step()
    assert "CLEAN_SKIPPED" in _codes(w)
    assert len(_asks(w)) == asked


# ---- 관제 매니저: 답을 기록하고 교통 층에 넘긴다 ----
def _manager(**over):
    lines = []
    fm = FleetManager(load_fleet_map("v7"), replace(load_params(), clean_avoid=True,
                                                    clean_avoid_path_check=True, **over),
                      ["pode3"], lambda: 0.0, ["pode3"])
    fm.record_to(lines.append)
    return fm, lines


def test_the_manager_records_a_plan_answer_and_passes_it_on():
    fm, lines = _manager()
    seen = []
    fm.traffic.on_plan_path = lambda *a: seen.append(a)
    fm.on_plan_path("pode3", 7, [[0.1, 0.2], (0.3, 0.4)], "")
    assert seen == [("pode3", 7, [(0.1, 0.2), (0.3, 0.4)], "")]
    rec = json.loads(lines[-1])
    assert rec["in"] == "on_plan_path" and rec["args"][:2] == ["pode3", 7]


@pytest.mark.parametrize("points", [[(0.1, float("nan"))], [(0.1,)], "xy", None, [("a", "b")]])
def test_a_bad_path_reaches_the_traffic_as_no_path(points):
    fm, _ = _manager()
    seen = []
    fm.traffic.on_plan_path = lambda *a: seen.append(a)
    fm.on_plan_path("pode3", 7, points, "")
    assert seen and seen[0][2] == [] and seen[0][3] == "bad path"


def test_a_plan_answer_for_an_unknown_robot_is_refused():
    fm, _ = _manager()
    seen = []
    fm.traffic.on_plan_path = lambda *a: seen.append(a)
    fm.on_plan_path("nobody", 7, [(0.1, 0.2)], "")
    assert not seen


def test_plan_path_cmd_is_a_plain_output():
    cmd = PlanPathCmd("pode3", 4, 0.5, 0.3, 0.0)
    assert not isinstance(cmd, (MoveCmd, EventOut))
    assert (cmd.robot, cmd.plan_id, cmd.x, cmd.y, cmd.yaw) == ("pode3", 4, 0.5, 0.3, 0.0)
