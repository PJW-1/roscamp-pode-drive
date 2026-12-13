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
from fleet_core.traffic.zone.clean_avoid import SAMPLE_SLACK_M, path_poses, path_touch
from test_zone_clean_avoid import S1_BOX, S2_CART, _codes, _feed, _gap_event, _stop_on
from test_zone_cleaning import CLEANER_NAME, World

KEEPOUT_S1 = (0.19, 0.0, 0.31, 0.2)  # 줄 0 남쪽 주차 칸 사이 금지 구역(s1b_1에서 몸 모서리가 4.6 mm 든 곳)


def _world(**over):
    return World(params=replace(load_params(), clean_avoid=True, clean_avoid_path_check=True,
                                **over))


def _asks(w):
    return [o for o in w.out if isinstance(o, PlanPathCmd)]


def _stop_and_ask(w, k, rect):
    """줄 k에서 rect 앞에 멈추고, 취소 뒤 정착 시간(arrival_settle_s)이 지나 planner에 물을 때까지 걸음을 잇는다."""
    a, b = _stop_on(w, k, rect)
    stopped = w.now
    while not _asks(w):
        assert w.now - stopped < w.params.arrival_settle_s + 0.5, "never asked the planner"
        w.step()
    return a, b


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
    # 표본 사이에서 몸이 움직이는 만큼(SAMPLE_SLACK_M)을 더해 본다: 표본 사이 어디서도 여유 0.03이 지켜진다
    edge = 0.03 + SAMPLE_SLACK_M
    for gap, touches in ((edge - 0.001, True), (edge, True), (edge + 0.001, False)):
        rect = (0.040 + gap, -0.01, 0.30, 0.01)
        assert bool(path_touch(pose, [rect], None, 0.03)) == touches, gap
    # 돌린 몸: 북쪽을 보면 앞 변이 y 0.040
    assert path_touch([(0.0, 0.0, math.pi / 2)], [(-0.01, 0.040 + edge - 0.001, 0.01, 0.2)], None, 0.03)
    assert not path_touch([(0.0, 0.0, math.pi / 2)], [(-0.01, 0.040 + edge + 0.001, 0.01, 0.2)], None, 0.03)


def test_the_slack_covers_the_largest_move_between_samples():
    # 표본 사이 몸 위 점이 움직이는 거리의 반: 곧은 걸음 1 cm, 제자리 돌기 5°(가장 먼 꼭짓점 0.0845 m)
    poses = path_poses([(0.0, 0.0), (0.30, 0.0), (0.30, 0.30)], math.pi, -math.pi / 2)
    from fleet_core.traffic.zone.clean_avoid import body_at
    worst = max(max(math.dist(p, q) for p, q in zip(body_at(*a), body_at(*b), strict=True))
                for a, b in zip(poses, poses[1:], strict=False))
    assert worst / 2 <= SAMPLE_SLACK_M + 1e-9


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
    a, b = _stop_and_ask(w, 0, S1_BOX)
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
    _stop_and_ask(w, 0, S1_BOX)
    _answer(w, _s1_south(w))
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes and not w.moves("nav_goal")
    gap = _gap_event(w)
    assert f"the planned path touches the keepout {KEEPOUT_S1}" in gap.detail
    assert 0 not in w.job.queue and w.job.detour is None
    assert w.job.avoid_gaps and w.job.avoid_gaps[0][0] == 0


def test_a_path_through_a_lethal_cell_is_skipped():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    # 줄 위를 곧게 지나 상자를 뚫는 길
    _answer(w, [w.pos[CLEANER_NAME], (ask.x, ask.y)])
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes
    assert "the planned path touches a lethal cell at" in _gap_event(w).detail


# ---- planner가 실패하거나 늦으면 건너뛴다 ----
def test_a_planner_failure_skips_the_rest_of_the_line():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    _answer(w, [], "ABORTED")
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert "the planner gave no path (ABORTED)" in _gap_event(w).detail


def test_no_answer_in_time_skips_and_a_late_answer_is_dropped():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    limit = w.params.clean_avoid_path_timeout_s
    started = w.now - 0.1  # 물은 걸음 시각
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
    _stop_and_ask(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id + 1000, _s1_north(w), "")
    w.step()
    codes = _codes(w)
    assert "CLEAN_AVOID_AROUND" not in codes and "CLEAN_AVOID_GAP" not in codes
    assert w.job.avoid_plan is not None


def test_another_leg_sent_while_asking_drops_the_ask_as_a_gap():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    m, job = w.t._robots[CLEANER_NAME], w.job
    leg = w.t._line_leg(m, job, job.queue[0])
    w.t._clean_send(m, job, leg)
    w.out += w.t.take_output()
    assert job.avoid_plan is None
    assert "was sent while asking the planner" in _gap_event(w).detail
    assert job.avoid_gaps and job.avoid_gaps[0][0] == 0


def test_an_old_costmap_at_answer_time_skips():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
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
    for _ in range(20):
        w.step()
    assert not _asks(w)
    assert not any(c.startswith("CLEAN_AVOID") for c in _codes(w))


def test_the_retry_line_still_gives_up_without_asking():
    # 바퀴 끝 다시 시도 줄에서 또 막히면 묻지 않고 CLEAN_SKIPPED(지금 흐름 그대로)
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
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



# ---- Codex 12-13 19:15 지적 ----
def test_the_check_uses_the_rounded_path_the_robot_drives():
    # 로봇(pode_fsm)은 받은 길의 모서리를 turn_radius_m 0.10으로 둥글게 깎아 따라간다. 꺾은선은 비켜 가도 깎은 안쪽이
    # 금지 사각형에 닿으면 건너뛴다
    from fleet_core.coverage import rounded
    from fleet_core.fleet_map.fleet_map import TURN_RADIUS_M
    pts = [(0.0, 0.0), (0.40, 0.0), (0.40, 0.40)]
    # 깎은 호(중심 (0.30, 0.10), 반지름 0.10)는 모서리 (0.40, 0.0)에서 이등분선을 따라 0.041 안쪽을 지난다. 이등분선 위
    # 모서리에서 0.131인 점: 두 변에서 0.0926(몸 반폭 0.056 + 여유 0.03 + 표본 여유 0.005 = 0.091 밖), 모서리 제자리
    # 돌기(뒤 모서리 0.0845 + 0.035 = 0.1195) 밖이라 꺾은선은 닿지 않고, 호에서는 0.0895라 닿는다
    t = 0.131
    px, py = 0.40 - t / math.sqrt(2), t / math.sqrt(2)
    rect = (px, py, px + 0.0001, py + 0.0001)
    poly_hit = path_touch(path_poses(pts, 0.0, math.pi / 2), [rect], None, 0.03)
    round_hit = path_touch(path_poses(rounded(pts, TURN_RADIUS_M), 0.0, math.pi / 2), [rect], None, 0.03)
    assert not poly_hit and round_hit
    from fleet_core.traffic.zone.clean_avoid import driven_path
    assert driven_path(pts) == rounded(pts, TURN_RADIUS_M)


def test_it_asks_only_after_the_cancel_settles():
    # 멈추며 줄 goal을 거둔 뒤 arrival_settle_s 동안은 묻지 않는다(로봇이 아직 움직이고 있을 수 있다)
    w = _world()
    _stop_on(w, 0, S1_BOX)
    m = w.t._robots[CLEANER_NAME]
    assert not _asks(w) and m.goal is None
    while w.now < m.settle_until - 1e-9:
        assert not _asks(w)
        w.step()
    w.step()
    assert _asks(w) and "CLEAN_AVOID_PLAN" in _codes(w)


def test_it_skips_when_it_cannot_ask_in_time():
    # 정착을 기다리다 다른 goal이 살아 있어 묻지 못한 채 상한(정착 + 답 상한)을 넘으면 건너뛴다
    w = _world()
    _stop_on(w, 0, S1_BOX)
    m = w.t._robots[CLEANER_NAME]
    m.settle_until = w.now + 100.0
    for _ in range(int((w.params.arrival_settle_s + w.params.clean_avoid_path_timeout_s) / 0.1) + 3):
        w.step()
    assert not _asks(w)
    assert "did not settle to ask the planner" in _gap_event(w).detail
    assert w.job.avoid_plan is None


def test_an_answer_used_late_is_stale():
    # 제때 받은 답이라도 쓰지 못하고 1 s 넘게 지나면(보류 등) 건너뛴다
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    m = w.t._robots[CLEANER_NAME]
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id, _s1_north(w), "")
    w.now += 1.5  # 걸음 없이 시간만 지남(보류)
    w.step()
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert "the planner answer is stale" in _gap_event(w).detail
    assert m.goal is None or m.goal.target != "clean_detour_0"


def test_an_answer_after_the_robot_moved_is_stale():
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    ask = _asks(w)[-1]
    path = _s1_north(w)
    x, y = w.pos[CLEANER_NAME]
    w.pos[CLEANER_NAME] = (x - 0.05, y)
    w.step()
    w.t.on_plan_path(CLEANER_NAME, ask.plan_id, path, "")
    w.step()
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert "the planner answer is stale" in _gap_event(w).detail


def test_the_meeting_watch_runs_while_asking():
    # 묻는 동안에도 만남 감시가 돈다. 비키기 다리를 보내면 묻던 다리는 건너뛴 구간으로 둔다
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    seen = []
    orig = w.t._clean_watch_meeting

    def spy(m, job, now):
        seen.append(now)
        return orig(m, job, now)
    w.t._clean_watch_meeting = spy
    w.step()
    assert seen and w.job.avoid_plan is not None



def test_the_step_checks_the_driven_path_not_the_raw_answer(monkeypatch):
    # 걸음은 planner 답이 아니라 driven_path(로봇이 따라갈 둥근 길)를 검사한다: driven_path가 금지 구역을 지나면 건너뛴다
    import fleet_core.traffic.zone.clean_avoid as ca
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    south = _s1_south(w)
    monkeypatch.setattr(ca, "driven_path", lambda pts: south)
    _answer(w, _s1_north(w))
    assert "CLEAN_AVOID_AROUND" not in _codes(w)
    assert f"the planned path touches the keepout {KEEPOUT_S1}" in _gap_event(w).detail



# ---- Codex 12-13 20:23 재검토 지적 ----
def test_the_time_limits_hold_while_the_meeting_watch_acts():
    # 만남 감시가 계속 참(붙어 서서 기다림 등)이어도 묻기 · 답 상한은 지나면 건너뛴다
    w = _world()
    _stop_and_ask(w, 0, S1_BOX)
    w.t._clean_watch_meeting = lambda m, job, now: True
    for _ in range(int(w.params.clean_avoid_path_timeout_s / 0.1) + 3):
        w.step()
    assert f"the planner did not answer in {w.params.clean_avoid_path_timeout_s:g} s" in _gap_event(w).detail
    assert w.job.avoid_plan is None
    # 묻기 전(정착 기다림)에도 같다
    w = _world()
    _stop_on(w, 0, S1_BOX)
    w.t._clean_watch_meeting = lambda m, job, now: True
    for _ in range(int((w.params.arrival_settle_s + w.params.clean_avoid_path_timeout_s) / 0.1) + 3):
        w.step()
    assert not _asks(w) and "did not settle to ask the planner" in _gap_event(w).detail


def test_it_does_not_ask_after_the_ask_deadline():
    # 마감(정착 + 답 상한)까지 모드가 맞지 않다가 그 뒤에 맞아도 묻지 않고 건너뛴다
    w = _world()
    _stop_on(w, 0, S1_BOX)
    m = w.t._robots[CLEANER_NAME]
    m.mode_wait = True
    ask_by = w.job.avoid_plan.ask_by
    while w.now <= ask_by - 0.05:
        w.t._avoid_plan_step(m, w.job, w.now)  # 모드 대기 중에는 걸음이 묻지 않는다
        w.now += 0.1
    m.mode_wait = False
    w.now = ask_by + 0.01
    w.t._avoid_plan_step(m, w.job, w.now)
    w.out += w.t.take_output()
    assert not _asks(w)
    assert "did not settle to ask the planner" in _gap_event(w).detail
