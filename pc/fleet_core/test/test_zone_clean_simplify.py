"""청소 로봇 규칙 줄이기(12-09): 규칙 1 상자(clean_box_skip), 규칙 2 좁은 곳(clean_keep_line).

교통 층(ZoneTraffic)만 v7 지도로 세우고 보고와 결과를 손으로 넣는다(test_zone_cleaning의 World).
"""
from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fleet_core.common.commands import CancelCmd, RetreatCmd
from fleet_core.common.params import check_measures, load_params
from fleet_core.traffic.zone.cleaning import BOX_BACK, LINE, LINE_NAV, _path_gap
from fleet_core.traffic.zone.robots import Goal
from fleet_core.traffic.zone.routes import Route
from test_zone_cleaning import CLEANER_NAME, World, _blocked


def _box(**kw):
    return replace(load_params(), clean_box_skip=True, **kw)


def _keep(**kw):
    return replace(load_params(), clean_keep_line=True, clean_tuck_rows=0, **kw)


def _cancels(w, goal_id):
    return [o for o in w.out if isinstance(o, CancelCmd) and o.goal_id == goal_id]


def _retreats(w):
    return [o for o in w.out if isinstance(o, RetreatCmd) and o.robot == CLEANER_NAME]


def _east(w, k=None):
    """동쪽으로 가는 줄의 시작점에 선다. 보고 yaw가 0이라 몸 방향이 줄 방향이다."""
    k, a, b, line = w.to_line(w.east_line() if k is None else k)
    assert abs(b[1] - a[1]) < 1e-9 and b[0] > a[0]
    return k, a, b, line


# ---- 파라미터 ----
def test_the_new_keys_are_loaded_and_off_by_default():
    p = load_params()
    assert p.clean_box_skip is False and p.clean_keep_line is False
    assert p.clean_box_clear_m == pytest.approx(0.076)
    assert p.clean_deadlock_s == pytest.approx(20.0)


@pytest.mark.parametrize("key", ["clean_box_clear_m", "clean_deadlock_s"])
def test_the_new_measures_must_be_positive(key):
    with pytest.raises(ValueError, match=key):
        check_measures(replace(load_params(), **{key: 0.0}))


# ---- 규칙 1: 상자 ----
def test_with_box_skip_off_a_blocked_line_still_detours():
    w = World()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.25), "unknown"))
    assert w.events("CLEAN_DETOUR") and not w.events("CLEAN_LINE_UNCLEANED")


def test_a_blocked_line_is_not_retried_and_its_rest_is_left_uncleaned():
    w = World(params=_box())
    k, a, b, line = _east(w)
    here = w.at(a, b, 0.3)
    w.pos[CLEANER_NAME] = here
    seen = w.at(a, b, 0.45)
    _blocked(w, 2.3, obstacle=(*seen, "unknown"))
    assert _cancels(w, line.goal_id)
    assert not w.events("CLEAN_DETOUR") and not w.moves("nav_goal")
    ev = w.events("CLEAN_LINE_UNCLEANED")
    assert len(ev) == 1 and ev[0].detail.startswith(f"line {k} (")
    assert f"box at ({seen[0]:.3f}, {seen[1]:.3f})" in ev[0].detail
    job = w.job
    assert job.uncleaned == [k]
    assert k not in job.queue and k not in job.waiting and k not in job.skipped
    # 닦은 부분만 줄로 남는다(덮음 보고에 쓴다)
    assert job.segs[k][0] == a and math.dist(job.segs[k][1], here) < 1e-6
    assert len(job.boxes) == 1 and math.dist(job.boxes[0], seen) < 1e-9
    # 이미 몸 틈 밖이라 물러나지 않는다
    assert not w.events("CLEAN_BOX_BACKUP") and not _retreats(w)
    # 다음 줄로 가고, 이 바퀴에 줄 k를 다시 보내지 않는다
    w.state[CLEANER_NAME] = "MOVING"
    for _ in range(3):
        w.step()
    assert job.leg is not None and job.leg.kind == LINE and job.leg.line != k
    assert not w.events("CLEAN_LINE_DEFERRED")


def test_a_transport_at_the_blocking_point_is_deferred_as_before():
    w = World({"pode1": "P-2", CLEANER_NAME: "P-1"}, _box())
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    w.pos["pode1"] = w.at(a, b, 0.3)
    w.state["pode1"] = "MOVING"
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.2), "unknown"))
    assert not w.events("CLEAN_LINE_UNCLEANED") and w.job.boxes == []
    assert any(f"line {k} (1): blocked for 2 s by pode1" in e.detail
               for e in w.events("CLEAN_LINE_DEFERRED"))


def test_inside_the_body_gap_it_backs_straight_out_then_goes_on():
    w = World(params=_box())
    k, a, b, line = _east(w)
    here = w.at(a, b, 0.3)
    w.pos[CLEANER_NAME] = here
    box = w.at(a, b, 0.35)
    _blocked(w, 2.3, obstacle=(*box, "unknown"))
    clear, res = w.params.clean_box_clear_m, w.t._clean_plan.grid.res
    back = _retreats(w)
    assert len(back) == 1 and len(w.events("CLEAN_BOX_BACKUP")) == 1
    job = w.job
    assert job.leg.kind == BOX_BACK
    end = job.leg.points[-1]
    # 똑바로 뒤로(줄 반대쪽), 몸 틈 밖까지, 한 칸 넘게 더 가지 않는다
    assert abs(end[1] - here[1]) < 1e-9 and end[0] < here[0]
    assert clear < math.dist(end, box) <= clear + res + 1e-9
    assert math.dist(back[0].path[-1][:2], end) < 1e-6
    w.pos[CLEANER_NAME] = end
    w.state[CLEANER_NAME] = "IDLE"
    w.t.on_retreat_result(CLEANER_NAME, back[0].goal_id, True)
    w.out += w.t.take_output()
    w.step()
    assert job.leg is not None and job.leg.kind == LINE and job.leg.line != k
    # 다음 줄로 가는 길은 상자 몸 틈 밖을 지난다(줄 자체 전까지)
    nxt = w.moves("follow_path")[-1]
    start = job.segs[job.leg.line][0]
    pts = [pt[:2] for pt in nxt.path]
    upto = next(i for i, pt in enumerate(pts) if math.dist(pt, start) < 1e-6)
    assert _path_gap(box, pts[:upto + 1]) > clear


def test_a_failed_backup_is_a_clean_stuck_and_it_backs_up_again_before_any_line():
    w = World(params=_box())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.35), "unknown"))
    back = _retreats(w)[0]
    w.t.on_retreat_result(CLEANER_NAME, back.goal_id, False, "RETREAT_FAILED")
    w.out += w.t.take_output()
    assert w.events("CLEAN_STUCK") and w.job.stuck_count == 1
    assert w.job.stage == "lines" and w.job.leg is None
    w.state[CLEANER_NAME] = "IDLE"
    lines = len(w.moves("follow_path"))
    w.step()
    assert len(_retreats(w)) == 1 and len(w.moves("follow_path")) == lines
    # clean_retry_s 뒤 몸 틈 밖으로 다시 물러나고, 나온 뒤에야 다음 줄을 짠다
    w.now += w.params.clean_retry_s
    w.step()
    again = _retreats(w)
    assert len(again) == 2 and w.job.leg.kind == BOX_BACK
    assert len(w.moves("follow_path")) == lines and not w.job.uncleaned[1:]
    w.pos[CLEANER_NAME] = w.job.leg.points[-1]
    w.t.on_retreat_result(CLEANER_NAME, again[-1].goal_id, True)
    w.out += w.t.take_output()
    w.step()
    assert w.job.leg is not None and w.job.leg.kind == LINE


def test_no_room_behind_is_a_clean_stuck_without_a_backup(monkeypatch):
    w = World(params=_box())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    plan = w.t._clean_plan
    monkeypatch.setattr(plan, "clear", lambda pts: False)
    _blocked(w, 0.1)
    _blocked(w, 2.2, obstacle=(*w.at(a, b, 0.35), "unknown"))
    assert not _retreats(w) and w.events("CLEAN_LINE_UNCLEANED")
    assert any("box gap" in e.detail for e in w.events("CLEAN_STUCK"))
    # 몸 틈 안에 선 동안은 줄을 보내지 않고 clean_retry_s마다 다시 본다
    lines = len(w.moves("follow_path"))
    w.state[CLEANER_NAME] = "IDLE"
    for _ in range(10):
        w.step()
    assert len(w.moves("follow_path")) == lines and w.job.stuck_count == 1
    w.now += w.params.clean_retry_s
    w.step()
    assert w.job.stuck_count == 2 and w.job.uncleaned == [k]


def test_ways_to_the_next_lines_keep_out_of_known_box_gaps(monkeypatch):
    w = World(params=_box())
    k, a, b, line = _east(w)
    plan, seen = w.t._clean_plan, []
    real = plan.way

    def spy(here, to, away=()):
        seen.append(tuple(away))
        return real(here, to, away)

    monkeypatch.setattr(plan, "way", spy)
    w.job.boxes.append((9.0, 9.0))
    w.t._line_leg(w.t._robots[CLEANER_NAME], w.job, w.job.queue[0])
    assert seen and ((9.0, 9.0), w.params.clean_box_clear_m) in seen[-1]


def test_box_gaps_are_not_used_with_box_skip_off(monkeypatch):
    w = World()
    k, a, b, line = _east(w)
    plan, seen = w.t._clean_plan, []
    real = plan.way
    monkeypatch.setattr(plan, "way", lambda here, to, away=(): seen.append(tuple(away))
                        or real(here, to, away))
    w.job.boxes.append((9.0, 9.0))
    w.t._line_leg(w.t._robots[CLEANER_NAME], w.job, w.job.queue[0])
    assert seen == [()]


def test_a_line_only_reached_through_a_box_gap_is_left_uncleaned():
    w = World(params=_box())
    k, a, b, line = _east(w)
    job = w.job
    w.t._cancel_goal(w.t._robots[CLEANER_NAME])
    job.goal_id, job.leg = None, None
    nxt = job.queue[0]
    job.boxes.append(job.segs[nxt][0])  # 그 줄 시작점이 몸 틈 안
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    ev = [e for e in w.events("CLEAN_LINE_UNCLEANED") if e.detail.startswith(f"line {nxt} (")]
    assert ev and nxt in job.uncleaned and nxt not in job.waiting
    assert job.leg is None or job.leg.line != nxt


def test_the_lap_report_names_uncleaned_lines_and_counts_their_cleaned_part():
    w = World(params=_box())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.45), "unknown"))
    job = w.job
    plan = w.t._clean_plan
    w.t._clean_lap_report(w.t._robots[CLEANER_NAME], job, "test")
    w.out += w.t.take_output()
    detail = w.events("CLEAN_LAP_DONE")[-1].detail
    assert detail.endswith(f", uncleaned [{k}]")
    part = plan.covered([job.segs[k]])
    assert part > 0.0 and f"covered {part:.3f} of" in detail


def test_a_new_lap_forgets_boxes_and_uncleaned_lines():
    w = World(params=_box())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.45), "unknown"))
    job = w.job
    assert job.boxes and job.uncleaned
    w.t._clean_carry_lap(w.t._robots[CLEANER_NAME], job, w.now + 1.0)
    assert job.boxes == [] and job.uncleaned == []


# ---- 규칙 2: 좁은 곳 ----
def _no_place(monkeypatch, t):
    monkeypatch.setattr(t, "_clean_yield_leg", lambda *args: None)
    monkeypatch.setattr(t, "_clean_backup_leg", lambda *args: None)
    monkeypatch.setattr(t, "_clear_of", lambda *args: False)


def _keep_world(monkeypatch, pode1_s, k=None, s=0.3):
    """동쪽 줄 s 자리에 선 청소 로봇과 같은 줄 pode1_s 자리의 운반 로봇. 비킬 곳은 없다."""
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, _keep())
    k, a, b, line = _east(w, k)
    w.pos[CLEANER_NAME] = w.at(a, b, s)
    w.pos["pode1"] = w.at(a, b, pode1_s)
    w.step()
    _no_place(monkeypatch, w.t)
    return w, k, a, b, line


def _hold_node(w, avoid=()):
    """청소 로봇이 쥘 수 있는 공유 지점 가운데 청소 로봇에 가장 가까운 것(avoid는 뺀다)."""
    t = w.t
    c = t._robots[CLEANER_NAME]
    cands = [n for n in t.site.nodes if n not in avoid and t._holdable(c, n)]
    return min(cands, key=lambda n: math.dist((c.x, c.y), t.site.node_pose(n)))


def _route_through_cleaner(w, granted=0, node=None, avoid=()):
    """pode1에 청소 로봇 자리를 지나 node로 가는 경로(edge 하나)를 준다. 그 지점을 쥐면 pode1은 그 앞에서 기다린다."""
    t = w.t
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = node or _hold_node(w, avoid)
    pts = ((pode1.x, pode1.y), (c.x, c.y), tuple(t.site.node_pose(node)))
    edge = SimpleNamespace(a="P-3", b=node, points=pts, zones=(), lane="", mode="nav_goal")
    pode1.route = Route("W", [edge], granted=granted)
    return node


def test_with_keep_line_off_no_place_still_goes_home(monkeypatch):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, replace(load_params(), clean_tuck_rows=0))
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    w.step()
    _no_place(monkeypatch, w.t)
    assert w.t._clean_make_way(w.t._robots[CLEANER_NAME], w.t._robots["pode1"], "test")
    w.out += w.t.take_output()
    assert w.events("CLEAN_HOME") and not w.events("CLEAN_KEEP_LINE") and not w.events("CLEAN_HOLD")


def test_no_place_keeps_the_line_going_away_from_the_transport(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.0)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    assert t._clean_make_way(c, pode1, "test")
    w.out += t.take_output()
    assert not w.events("CLEAN_HOME") and not job.homing
    ev = w.events("CLEAN_KEEP_LINE")
    assert len(ev) == 1 and ev[0].detail.startswith(f"keeps line {k} to leave pode1's way")
    assert job.leg.kind == LINE and job.leg.line == k and k not in job.queue
    move = w.moves("follow_path")[-1]
    pts = [pt[:2] for pt in move.path]
    assert math.dist(pts[0], w.at(a, b, 0.3)) < 1e-6 and math.dist(pts[-1], b) < 1e-6
    # 그 줄을 가는 동안은 다시 만나도 거두지 않는다
    goal = job.goal_id
    before = len([o for o in w.out if isinstance(o, CancelCmd)])
    assert t._clean_make_way(c, pode1, "test")
    w.out += t.take_output()
    assert job.goal_id == goal
    assert len([o for o in w.out if isinstance(o, CancelCmd)]) == before


def test_the_kept_line_holds_its_nodes_so_the_transport_waits(monkeypatch):
    # 줄 9는 Q1 · Q2 옆을 지난다. 운반 로봇은 0.25 m 뒤(clean_conflict_reach_m 밖)
    w, k, a, b, line = _keep_world(monkeypatch, 0.0, k=9, s=0.25)
    t = w.t
    assert t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
    nodes = t._cleaners[CLEANER_NAME].leg.nodes
    assert nodes and all(t.grants.node_holder(n) == CLEANER_NAME for n in nodes)


def test_a_line_that_closes_in_holds_a_point_so_the_transport_waits_before_it(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = _route_through_cleaner(w)
    assert t._clean_make_way(c, pode1, "test")
    w.out += t.take_output()
    assert not w.events("CLEAN_HOME") and not w.events("CLEAN_KEEP_LINE")
    holds = w.events("CLEAN_HOLD")
    assert len(holds) == 1 and holds[0].detail.startswith(f"holds {node} so pode1 waits before it")
    assert "closes in on pode1" in holds[0].detail
    assert job.goal_id is None and job.queue[0] == k and job.hold_node == node
    # 구역 예약: pode1은 그 지점을 받지 못하고 기다린다
    assert t.grants.node_holder(node) == CLEANER_NAME
    assert not t.grants.take("pode1", (), [node]) and node in t.grants.waiting()["pode1"]
    # 같은 지점이면 다시 알리지 않는다
    w.now += w.params.clean_retry_s + 0.1
    t._clean_make_way(c, pode1, "test")
    w.out += t.take_output()
    assert len(w.events("CLEAN_HOLD")) == 1


def test_with_no_point_to_hold_it_goes_home_like_main(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    assert t._robots["pode1"].route is None
    assert t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
    w.out += t.take_output()
    home = w.events("CLEAN_HOME")
    assert len(home) == 1 and "cannot yield to pode1: no place out of its way" in home[0].detail
    assert "closes in on pode1" in home[0].detail and "pode1 has no route" in home[0].detail
    assert job.homing and not w.events("CLEAN_HOLD") and job.hold_node == ""


def test_no_point_when_the_transport_already_holds_the_way_past_it(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t = w.t
    _route_through_cleaner(w, granted=1)
    # 집으로 가는 다리를 못 보내면 main과 같이 False(갇힘 기록)다. 여기서는 정한 동작만 본다
    t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
    w.out += t.take_output()
    assert "pode1 already holds the way past it" in w.events("CLEAN_HOME")[0].detail
    assert not w.events("CLEAN_HOLD")


def _holding(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    node = _route_through_cleaner(w)
    t = w.t
    assert t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
    w.out += t.take_output()
    assert w.job.hold_node == node
    return w, node, (a, b)


def test_the_held_point_is_let_go_once_the_cleaner_is_out_of_the_way(monkeypatch):
    w, node, (a, b) = _holding(monkeypatch)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    assert not t._clean_hold_watch(c, job, w.now)
    assert t.grants.node_holder(node) == CLEANER_NAME
    # 경로에서 띠 거리 밖으로
    x, y = w.pos[CLEANER_NAME]
    w.pos[CLEANER_NAME] = (x, y + 0.6)
    w.report()
    assert not t._clean_hold_watch(c, job, w.now)
    w.out += t.take_output()
    end = w.events("CLEAN_HOLD_END")
    assert len(end) == 1 and "out of pode1's way" in end[0].detail
    assert t.grants.node_holder(node) == "" and job.hold_node == ""


def test_the_held_point_is_let_go_when_the_transport_no_longer_passes_it(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    _route_through_cleaner(w, node=_hold_node(w, avoid=(node,)))
    assert not t._clean_hold_watch(t._robots[CLEANER_NAME], job, w.now)
    w.out += t.take_output()
    assert "pode1 no longer passes it" in w.events("CLEAN_HOLD_END")[0].detail
    assert t.grants.node_holder(node) == ""


def test_a_transport_waiting_for_the_held_point_is_not_a_meeting(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    assert not t.grants.take("pode1", (), [node])
    met, _ = t._clean_meeting(c, job)
    assert met is None
    # 쥔 지점을 놓으면 그 기다림은 다시 만남이다(다른 지점을 쥔 것으로 바꿔 본다)
    job.hold_node = _hold_node(w, avoid=(node,))
    met, why = t._clean_meeting(c, job)
    assert met is not None and met.name == "pode1" and why == f"pode1 waits for ['{node}'] it holds"


def test_a_waiting_transport_the_cleaner_comes_close_to_is_a_meeting_again(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    assert not t.grants.take("pode1", (), [node])
    w.pos[CLEANER_NAME] = (pode1.x - 0.2, pode1.y)
    w.report()
    met, why = t._clean_meeting(c, job)
    assert met is not None and met.name == "pode1"


def test_a_goal_end_does_not_let_go_of_the_held_point(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    t._clean_release(t._robots[CLEANER_NAME], job, ended=True)
    assert t.grants.node_holder(node) == CLEANER_NAME


def test_a_line_that_ends_in_the_transport_way_holds(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.0)
    t = w.t
    pode1 = t._robots["pode1"]
    # pode1의 남은 길이 줄 끝을 지난다
    pode1.goal = Goal("move", 900, 0, "W", "nav_goal")
    monkeypatch.setattr(t, "_clean_band", lambda other, full=False: [w.pos["pode1"], b])
    _route_through_cleaner(w)
    assert t._clean_make_way(t._robots[CLEANER_NAME], pode1, "test")
    w.out += t.take_output()
    assert not w.events("CLEAN_KEEP_LINE")
    assert "ends in pode1's way" in w.events("CLEAN_HOLD")[0].detail


def test_holding_tries_again_only_every_clean_retry_s(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    _route_through_cleaner(w)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    calls = []
    real = t._line_leg
    monkeypatch.setattr(t, "_line_leg", lambda *args, **kw: calls.append(1) or real(*args, **kw))
    t._clean_make_way(c, pode1, "test")
    first = len(calls)
    w.now += 1.0
    t._clean_make_way(c, pode1, "test")
    assert len(calls) == first
    w.now += w.params.clean_retry_s
    t._clean_make_way(c, pode1, "test")
    assert len(calls) > first and job.goal_id is None


def test_holding_keeps_the_line_once_the_transport_has_moved_behind(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    node = _route_through_cleaner(w)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    t._clean_make_way(c, pode1, "test")
    assert job.goal_id is None and job.hold_node == node
    w.pos["pode1"] = w.at(a, b, 0.0)
    w.report("pode1")
    w.now += w.params.clean_retry_s + 0.1
    assert t._clean_make_way(c, pode1, "test")
    w.out += t.take_output()
    assert w.events("CLEAN_KEEP_LINE") and job.leg.line == k
    # 줄을 이으면 규칙 2의 쥠은 끝나고, 그 지점은 줄의 다른 지점처럼 줄 끝에서 놓는다(다른 시험)
    assert job.hold_node == "" and w.events("CLEAN_HOLD_END")
    assert t.grants.node_holder(node) == CLEANER_NAME


def test_keeping_the_line_does_not_let_go_of_a_held_point_the_line_uses(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = t._line_leg(c, job, k).nodes[-1]
    _route_through_cleaner(w, node=node)
    monkeypatch.setattr(t, "_hold_point", lambda m, other: (node, ""))
    t._clean_make_way(c, pode1, "test")
    assert job.hold_node == node
    w.pos["pode1"] = w.at(a, b, 0.0)
    w.report("pode1")
    w.now += w.params.clean_retry_s + 0.1
    assert t._clean_make_way(c, pode1, "test")
    assert job.leg.line == k and job.hold_node == ""
    # 이어 가는 줄이 지날 수 있는 지점이다: 줄 도중에 놓으면 운반 로봇이 받는다. 줄이 끝나면 놓는다
    assert t.grants.node_holder(node) == CLEANER_NAME
    w.state[CLEANER_NAME] = "MOVING"
    w.pos[CLEANER_NAME] = job.leg.points[-1]
    w.finish(job.goal_id)
    w.step()
    assert t.grants.node_holder(node) != CLEANER_NAME


def test_going_home_keeps_the_held_point_until_out_of_the_way(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    t._clean_go_home(c, job, "test", "")
    assert job.homing
    assert not t._clean_hold_watch(c, job, w.now)
    assert job.hold_node == node and t.grants.node_holder(node) == CLEANER_NAME
    # 집 자리로 들어가는 단계도 아직 그 길 위면 쥔다
    job.stage = "bay_in"
    assert not t._clean_hold_watch(c, job, w.now)
    assert job.hold_node == node
    x, y = w.pos[CLEANER_NAME]
    w.pos[CLEANER_NAME] = (x, y + 0.6)
    w.report()
    t._clean_hold_watch(c, job, w.now)
    assert job.hold_node == ""
    assert t.grants.node_holder(node) != CLEANER_NAME or node in job.leg.nodes


def test_going_home_lets_go_after_clean_deadlock_s_without_sending_home_again(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    t._clean_go_home(c, job, "test", "")
    w.out += t.take_output()
    homes = len(w.events("CLEAN_HOME"))
    start, limit = w.now, w.params.clean_deadlock_s
    assert not t._clean_hold_watch(c, job, start)
    # 집 다리를 못 보내 그 자리에 갇혀도 운반 로봇을 끝없이 세우지 않는다
    assert not t._clean_hold_watch(c, job, start + limit - 0.5)
    assert job.hold_node == node
    assert not t._clean_hold_watch(c, job, start + limit + 0.5)
    w.out += t.take_output()
    assert job.hold_node == "" and "after going home" in w.events("CLEAN_HOLD_END")[-1].detail
    assert len(w.events("CLEAN_HOME")) == homes and not w.events("CLEAN_DEADLOCK")


def test_a_transport_still_driving_to_its_wait_point_is_a_meeting(monkeypatch):
    w, node, _ = _holding(monkeypatch)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    assert not t.grants.take("pode1", (), [node])
    # 이미 받은 앞 구간을 아직 달리는 중: 그 구간을 다 쓰기 전에는 서 있는 것으로 보지 않는다
    hold_edge = pode1.route.edges[0]
    mid = ((pode1.x + c.x) / 2, (pode1.y + c.y) / 2)
    pre = SimpleNamespace(a="P-3", b="P-3", points=((pode1.x, pode1.y), mid), zones=(), lane="",
                          mode="nav_goal")
    pode1.route = Route("W", [pre, hold_edge], granted=1)
    met, _ = t._clean_meeting(c, job)
    assert met is not None and met.name == "pode1"
    pode1.route.done = 1
    met, _ = t._clean_meeting(c, job)
    assert met is None


def _two_stretch_route(w, granted=1):
    """pode1 경로: 받은 첫 구간(멈출 수 있는 지점까지, 청소 로봇에서 멂)과, 청소 로봇 곁을 지나는 받지 않은 다음 구간."""
    t = w.t
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    here, reach = (c.x, c.y), t._band_reach()
    stops = [n for n in t.site.nodes if t.site.can_wait(n)
             and _path_gap(here, [(pode1.x, pode1.y), t.site.node_pose(n)]) > reach
             and math.dist(here, t.site.node_pose(n)) > reach]
    stop = min(stops, key=lambda n: math.dist((pode1.x, pode1.y), t.site.node_pose(n)))
    node = _hold_node(w, avoid=(stop,))
    e0 = SimpleNamespace(a="P-3", b=stop, points=((pode1.x, pode1.y), t.site.node_pose(stop)),
                         zones=(), lane="", mode="nav_goal")
    e1 = SimpleNamespace(a=stop, b=node, zones=(), lane="", mode="nav_goal",
                         points=(t.site.node_pose(stop), here, t.site.node_pose(node)))
    pode1.route = Route("W", [e0, e1], granted=granted)
    return node


def test_a_next_stretch_past_the_cleaner_with_no_place_is_held_before_it_is_taken(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    node = _two_stretch_route(w)
    t._clean_foresee(t._robots["pode1"], t._robots["pode1"].route)
    w.out += t.take_output()
    holds = w.events("CLEAN_HOLD")
    assert job.hold_node == node and job.hold_for == "pode1" and len(holds) == 1
    assert holds[0].detail.startswith(f"holds {node} so pode1 waits before it")
    assert t.grants.node_holder(node) == CLEANER_NAME
    # 하던 일은 그대로다(줄을 거두지 않는다)
    assert not w.events("CLEAN_HOME") and not w.events("CLEAN_YIELD")


def test_foresight_leaves_it_to_yielding_when_there_is_a_place(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    _two_stretch_route(w)
    monkeypatch.setattr(t, "_clean_yield_leg", lambda *args: object())
    t._clean_foresee(t._robots["pode1"], t._robots["pode1"].route)
    assert job.hold_node == ""


def test_foresight_does_nothing_once_the_stretch_is_taken_or_with_keep_line_off(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    _two_stretch_route(w, granted=2)
    t._clean_foresee(t._robots["pode1"], t._robots["pode1"].route)
    assert job.hold_node == "" and c.name == CLEANER_NAME
    w2 = World({"pode1": "P-3", CLEANER_NAME: "P-1"})
    k2, a2, b2, _ = _east(w2)
    w2.pos[CLEANER_NAME] = w2.at(a2, b2, 0.3)
    w2.pos["pode1"] = w2.at(a2, b2, 0.8)
    w2.step()
    _no_place(monkeypatch, w2.t)
    _two_stretch_route(w2)
    w2.t._clean_foresee(w2.t._robots["pode1"], w2.t._robots["pode1"].route)
    assert w2.job.hold_node == ""


def test_a_new_route_past_the_cleaner_waits_at_its_start(monkeypatch):
    # 새 경로를 받는 틱에 구간을 바로 받으므로, 받기 직전(goals._take)에 청소 로봇이 먼저 쥔다
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = _two_stretch_route(w, granted=0)
    route = pode1.route
    route.edges = route.edges[1:]
    route.edges[0] = SimpleNamespace(**{**vars(route.edges[0]),
                                        "points": ((pode1.x, pode1.y), *route.edges[0].points[1:])})
    pode1.route = None
    assert t._take(pode1, route) is not None
    assert job.hold_node == node and t.grants.node_holder(node) == CLEANER_NAME
    assert node in t.grants.waiting()["pode1"]
    # 경로를 아직 못 받고 기다리는 동안: 서 있는 것으로 보고, 쥔 때의 경로로 길을 본다
    met, _ = t._clean_meeting(c, job)
    assert met is None
    assert not t._clean_hold_watch(c, job, w.now) and job.hold_node == node
    x, y = w.pos[CLEANER_NAME]
    w.pos[CLEANER_NAME] = (x, y + 0.6)
    w.report()
    t._clean_hold_watch(c, job, w.now)
    assert job.hold_node == "" and t.grants.node_holder(node) == ""


def test_another_way_past_the_cleaner_is_refused_while_it_holds_for_that_transport(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = _two_stretch_route(w)
    assert t._take(pode1, pode1.route) is not None and job.hold_node == node
    # 다른 후보 경로: 쥔 지점을 비켜 청소 로봇 곁을 지난다
    other = _hold_node(w, avoid=(node,))
    alt = Route("W2", [SimpleNamespace(a="P-3", b=other, zones=(), lane="", mode="nav_goal",
                                       points=((pode1.x, pode1.y), (c.x, c.y),
                                               t.site.node_pose(other)))])
    assert t._take(pode1, alt) is not None
    assert t.grants.node_holder(other) != "pode1" and alt.granted == 0
    assert t.grants.waiting()["pode1"] == (node,)


def test_a_refused_way_names_the_held_point_in_its_want(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t = w.t
    c, pode1 = t._robots[CLEANER_NAME], t._robots["pode1"]
    node = _two_stretch_route(w)
    t._take(pode1, pode1.route)
    other = _hold_node(w, avoid=(node,))
    alt = Route("W2", [SimpleNamespace(a="P-3", b=other, zones=(), lane="", mode="nav_goal",
                                       points=((pode1.x, pode1.y), (c.x, c.y),
                                               t.site.node_pose(other)))])
    want = t._take(pode1, alt)
    assert want is not None and node in want.nodes


def test_foresight_tries_again_at_once_when_it_found_no_point_to_hold(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    pode1 = t._robots["pode1"]
    node = _two_stretch_route(w)
    real = t._hold_point
    monkeypatch.setattr(t, "_hold_point", lambda m, other: ("", "test"))
    t._clean_foresee(pode1, pode1.route)
    assert job.hold_node == ""
    # 쥘 지점이 없던 것은 다시 볼 시각을 미루지 않는다(그 지점이 곧 풀릴 수 있다)
    monkeypatch.setattr(t, "_hold_point", real)
    t._clean_foresee(pode1, pode1.route)
    assert job.hold_node == node


def test_foresight_looks_at_the_whole_merged_stretch(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t, job = w.t, w.job
    pode1 = t._robots["pode1"]
    node = _two_stretch_route(w, granted=0)
    # 첫 구간 끝까지만 보면 청소 로봇 곁 edge(1번)는 다음 구간이다
    t._clean_foresee(pode1, pode1.route)
    assert job.hold_node == ""
    # _take가 두 구간을 합쳐 받으면 그 끝까지 본다
    t._clean_foresee(pode1, pode1.route, 2)
    assert job.hold_node == node


def test_foresight_does_not_mix_in_the_current_nav_plan(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    t = w.t
    pode1 = t._robots["pode1"]
    _two_stretch_route(w)
    route, before, plan = pode1.route, Route("OLD", []), object()
    pode1.route, pode1.plan = before, plan
    seen = []

    def look(m, other):
        seen.append((other.route, other.plan))

    monkeypatch.setattr(t, "_clean_backup_leg", look)
    t._clean_foresee(pode1, route)
    assert seen == [(route, None)]
    assert pode1.route is before and pode1.plan is plan


def test_still_meeting_after_yielding_does_not_go_home_with_keep_line(monkeypatch):
    w = World({"pode1": "P-2", CLEANER_NAME: "P-1"}, _keep(clean_deadlock_s=1000.0))
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    w.step()
    pode1 = w.t._robots["pode1"]
    monkeypatch.setattr(w.t, "_clean_meeting", lambda m, job: (pode1, "test"))
    monkeypatch.setattr(w.t, "_clear_of", lambda *args: False)
    for _ in range(round((w.params.clean_yield_wait_s * 2 + 0.5) / 0.1)):
        w.step()
        if w.job.goal_id is not None and w.job.leg.kind != LINE:
            w.pos[CLEANER_NAME] = w.job.leg.points[-1]
            w.finish(w.job.goal_id)
    assert w.events("CLEAN_YIELD") and not w.events("CLEAN_HOME") and not w.job.homing


def test_the_deadlock_watch_sends_the_cleaner_home(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    node = _route_through_cleaner(w)
    t, job = w.t, w.job
    pode1 = t._robots["pode1"]
    monkeypatch.setattr(t, "_clean_meeting", lambda m, job: (pode1, "test"))
    w.state[CLEANER_NAME] = "IDLE"
    limit = w.params.clean_deadlock_s
    for _ in range(round((limit - 1.0) / 0.1)):
        w.step()
    assert w.events("CLEAN_HOLD") and not w.events("CLEAN_DEADLOCK")
    for _ in range(round(2.0 / 0.1)):
        w.step()
    dead = w.events("CLEAN_DEADLOCK")
    assert len(dead) == 1 and dead[0].detail.startswith("pode1 and it stood still")
    assert w.events("CLEAN_HOME") and job.homing
    # 집으로 가는 동안에도 그 길에서 벗어날 때까지 쥔다
    assert job.hold_node == node and t.grants.node_holder(node) == CLEANER_NAME


def test_the_deadlock_clock_starts_again_when_the_transport_moves(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.8)
    _route_through_cleaner(w)
    t = w.t
    pode1 = t._robots["pode1"]
    monkeypatch.setattr(t, "_clean_meeting", lambda m, job: (pode1, "test"))
    monkeypatch.setattr(t, "_keep_refusal", lambda *args: "test hold")
    w.state[CLEANER_NAME] = "IDLE"
    limit = w.params.clean_deadlock_s
    for _ in range(round((limit - 2.0) / 0.1)):
        w.step()
    x, y = w.pos["pode1"]
    w.pos["pode1"] = (x + 0.1, y)
    for _ in range(round((limit - 2.0) / 0.1)):
        w.step()
    # 교착은 아니다. 다만 쥔 지점으로 clean_deadlock_s 넘게 세운 채 길에서 못 벗어났으니 main처럼 집으로 간다
    assert not w.events("CLEAN_DEADLOCK")
    home = w.events("CLEAN_HOME")
    assert len(home) == 1 and "for pode1" in home[0].detail
    assert "is still in its way" in home[0].detail


def test_the_deadlock_watch_is_off_with_keep_line_off(monkeypatch):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, replace(load_params(), clean_tuck_rows=0))
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    w.step()
    pode1 = w.t._robots["pode1"]
    pode1.route = Route("W", [])
    monkeypatch.setattr(w.t, "_clean_meeting", lambda m, job: (pode1, "test"))
    monkeypatch.setattr(w.t, "_clear_of", lambda *args: True)
    for _ in range(round((w.params.clean_deadlock_s + 2.0) / 0.1)):
        w.step()
    assert not w.events("CLEAN_DEADLOCK")


# ---- 판 전 검토(Codex 12-09) 반영 ----
def _in_box_back(w):
    """상자 몸 틈 안에서 BLOCKED → 후진 다리를 보낸 상태."""
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.35), "unknown"))
    assert w.job.leg.kind == BOX_BACK
    return k, a, b


def test_a_blocked_box_backup_is_a_clean_stuck_and_waits_clean_retry_s():
    w = World(params=_box())
    _in_box_back(w)
    back = _retreats(w)[0]
    t0 = w.now
    _blocked(w, w.params.clean_blocked_s + 0.5)
    assert _cancels(w, back.goal_id)
    stuck = [e for e in w.events("CLEAN_STUCK") if "box gap" in e.detail]
    assert stuck and w.job.stuck_count == 1 and w.job.leg is None
    assert w.t._robots[CLEANER_NAME].retry_at >= t0 + w.params.clean_retry_s - 0.01


def test_a_running_box_backup_is_not_cut_by_a_meeting(monkeypatch):
    w = World({"pode1": "P-3", CLEANER_NAME: "P-1"}, _box())
    _in_box_back(w)
    t, job = w.t, w.job
    goal = job.goal_id
    pode1 = t._robots["pode1"]
    monkeypatch.setattr(t, "_clean_meeting", lambda m, job: (pode1, "test"))
    w.state[CLEANER_NAME] = "MOVING"
    for _ in range(5):
        w.step()
    assert job.goal_id == goal and job.leg.kind == BOX_BACK and not _cancels(w, goal)
    assert not w.events("CLEAN_YIELD") and not w.events("CLEAN_HOME")


def test_a_kept_line_must_leave_the_transport_way_for_good(monkeypatch):
    # 줄 가운데를 가로지르는 운반 로봇 길: 끝은 길 밖이어도 잇지 않는다
    # 줄 9(0.6 m): 청소 로봇 0.05, 운반 로봇은 그 뒤 0.3 m, 길은 0.25에서 가로지르고 끝(0.6)과는 0.35 m
    w, k, a, b, line = _keep_world(monkeypatch, -0.25, k=9, s=0.05)
    t = w.t
    pode1 = t._robots["pode1"]
    pode1.goal = Goal("move", 900, 0, "W", "nav_goal")
    mid = w.at(a, b, 0.25)
    band = [(mid[0], mid[1] + 0.6), (mid[0], mid[1] - 0.6)]
    assert _path_gap(b, band) > t._band_reach()
    monkeypatch.setattr(t, "_clean_band", lambda other, full=False: band)
    _route_through_cleaner(w)
    assert t._clean_make_way(t._robots[CLEANER_NAME], pode1, "test")
    w.out += t.take_output()
    assert not w.events("CLEAN_KEEP_LINE")
    assert "pode1's way" in w.events("CLEAN_HOLD")[0].detail


def test_a_kept_line_does_not_pass_a_node_the_transport_waits_for(monkeypatch):
    w, k, a, b, line = _keep_world(monkeypatch, 0.0, k=9, s=0.25)
    t = w.t
    leg = t._line_leg(t._robots[CLEANER_NAME], w.job, k)
    wanted = leg.nodes[-1]
    # 청소 로봇이 쥔 지점을 기다리는 것은 막지 않는다(지나가면 놓는다). 안 쥔 지점만 막는다
    t.grants.release_node(CLEANER_NAME, wanted)
    assert t.grants.node_holder(wanted) == ""
    monkeypatch.setattr(t, "_wanted", lambda other: [wanted] if other.name == "pode1" else [])
    # 띠는 따로 본다(다른 시험). 여기서는 기다리는 지점만 본다
    monkeypatch.setattr(t, "_clean_band", lambda other, full=False: None)
    _route_through_cleaner(w, avoid=(wanted,))
    assert t._clean_make_way(t._robots[CLEANER_NAME], t._robots["pode1"], "test")
    w.out += t.take_output()
    assert not w.events("CLEAN_KEEP_LINE")
    assert f"waits for ['{wanted}']" in w.events("CLEAN_HOLD")[0].detail


def test_a_kept_line_is_checked_again_for_another_transport(monkeypatch):
    w = World({"pode1": "P-3", "pode2": "P-2", CLEANER_NAME: "P-1"}, _keep())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    w.pos["pode1"] = w.at(a, b, 0.0)
    w.step()
    _no_place(monkeypatch, w.t)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    assert t._clean_make_way(c, t._robots["pode1"], "test")
    w.out += t.take_output()
    goal = job.goal_id
    assert goal == job.keep_goal
    # 이어 가는 줄 앞에 다른 운반 로봇이 들어선다
    w.pos["pode2"] = w.at(a, b, 0.9)
    w.report("pode2")
    # 쥘 지점이 없어 집으로 가는데 집 다리를 못 보내면 main과 같이 False다
    t._clean_make_way(c, t._robots["pode2"], "test")
    w.out += t.take_output()
    assert _cancels(w, goal) and job.goal_id != goal
    # 다시 본 결과: 줄 잇기 · 지점 쥐기 · (쥘 지점이 없으면) 집으로 가기 가운데 하나가 pode2를 두고 정해진다
    seen = w.events("CLEAN_HOLD") + w.events("CLEAN_KEEP_LINE") + w.events("CLEAN_HOME")
    assert any("pode2" in e.detail for e in seen)


def test_a_second_transport_met_while_keeping_is_not_hidden_by_the_first(monkeypatch):
    w = World({"pode1": "P-3", "pode2": "P-2", CLEANER_NAME: "P-1"}, _keep())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    w.pos["pode1"] = w.at(a, b, 0.0)
    w.step()
    _no_place(monkeypatch, w.t)
    t, job = w.t, w.job
    c = t._robots[CLEANER_NAME]
    assert t._clean_make_way(c, t._robots["pode1"], "test")
    w.out += t.take_output()
    goal = job.goal_id
    assert goal == job.keep_goal and job.keep_for == "pode1"
    # 두 운반 로봇 모두 청소 로봇이 쥔 지점을 기다린다: 앞 로봇(pode1)이 뒤 로봇을 가리면 안 된다
    real = t.grants.nodes_of
    monkeypatch.setattr(t.grants, "nodes_of",
                        lambda name: ("Q1",) if name == CLEANER_NAME else real(name))
    monkeypatch.setattr(t, "_wanted", lambda other: ["Q1"])
    met, _ = t._clean_meeting(c, job)
    assert met is not None and met.name == "pode2"
    w.state[CLEANER_NAME] = "MOVING"
    w.step()
    assert _cancels(w, goal)


def test_with_keep_line_off_the_first_met_transport_is_still_the_one(monkeypatch):
    w = World({"pode1": "P-3", "pode2": "P-2", CLEANER_NAME: "P-1"})
    k, a, b, line = _east(w)
    t, job = w.t, w.job
    real = t.grants.nodes_of
    monkeypatch.setattr(t.grants, "nodes_of",
                        lambda name: ("Q1",) if name == CLEANER_NAME else real(name))
    monkeypatch.setattr(t, "_wanted", lambda other: ["Q1"])
    met, why = t._clean_meeting(t._robots[CLEANER_NAME], job)
    assert met.name == "pode1" and why == "pode1 waits for ['Q1'] it holds"


# ---- 막힌 뒤 다음 줄 시작점은 Nav2 goal로(clean_box_nav), 상자 틈 갇힘 상한(clean_box_stuck_max) ----
def _nav(**kw):
    return _box(clean_box_nav=True, **kw)


def _boxed(w):
    """동쪽 줄 0.3에서 0.45의 상자로 막혀 못 닦음으로 적힌 상태(몸 틈 밖이라 물러나지 않음)."""
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.45), "unknown"))
    assert w.job.uncleaned == [k] and not _retreats(w)
    w.state[CLEANER_NAME] = "MOVING"
    return k, a, b


def _start_leg(w):
    """다음 tick에 보낸 다음 줄 시작점 다리와 그 MoveCmd."""
    w.step()
    leg = w.job.leg
    assert leg is not None and leg.kind == LINE_NAV
    return leg, w.moves("nav_goal")[-1]


def test_the_box_nav_keys_are_off_by_default():
    p = load_params()
    assert p.clean_box_nav is False and p.clean_box_stuck_max == 0
    assert p.clean_box_nav_s == pytest.approx(60.0)


def test_box_nav_measures_must_be_valid():
    with pytest.raises(ValueError, match="clean_box_nav_s"):
        check_measures(replace(load_params(), clean_box_nav_s=0.0))
    with pytest.raises(ValueError, match="clean_box_stuck_max"):
        replace(load_params(), clean_box_stuck_max=-1)


def test_with_box_nav_off_the_next_line_still_goes_as_a_fixed_path():
    w = World(params=_box())
    k, a, b = _boxed(w)
    w.step()
    assert w.job.leg.kind == LINE and not w.moves("nav_goal")


def test_after_a_box_the_next_line_start_is_a_nav2_goal():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    start, end = w.job.segs[nxt]
    assert nxt != k and leg.target == f"clean_start_{nxt}"
    assert math.dist((cmd.x, cmd.y), start) < 1e-6 and cmd.path == ()
    assert cmd.yaw == pytest.approx(math.atan2(end[1] - start[1], end[0] - start[0]))
    # 줄은 큐에 남는다(시작점에 닿은 뒤 줄로 보낸다)
    assert w.job.queue[0] == nxt and nxt not in w.job.uncleaned


def test_after_reaching_the_start_the_line_itself_goes_as_a_fixed_path():
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    start = w.job.segs[nxt][0]
    w.pos[CLEANER_NAME] = start
    w.finish(cmd.goal_id)
    w.step()
    assert w.job.leg.kind == LINE and w.job.leg.line == nxt
    fixed = w.moves("follow_path")[-1]
    assert fixed.target_id == f"clean_line_{nxt}" and math.dist(fixed.path[0][:2], start) < 1e-6
    # 다음 줄부터는 다시 고정 경로로 간다
    assert w.job.box_nav is False


def test_a_failed_nav2_start_leaves_that_line_uncleaned_and_tries_the_next_by_nav2():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    w.finish(cmd.goal_id, False, "NAV_FAILED")
    ev = [e for e in w.events("CLEAN_LINE_UNCLEANED") if e.detail.startswith(f"line {nxt} (")]
    assert len(ev) == 1 and "Nav2 goal to the line start failed (NAV_FAILED)" in ev[0].detail
    assert ", box at (" in ev[0].detail
    assert w.job.uncleaned == [k, nxt] and nxt not in w.job.queue
    # 아직 상자 곁: 그다음 줄 시작점도 Nav2 goal로 간다
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    leg2, _ = _start_leg(w)
    assert leg2.line not in (k, nxt)


def _late(w, k):
    return [e for e in w.events("CLEAN_LINE_UNCLEANED") if e.detail.startswith(f"line {k} (")]


def test_a_nav2_start_leg_over_its_time_limit_is_withdrawn_and_skipped():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt, limit = leg.line, w.params.clean_box_nav_s
    t0 = w.job.nav_until - limit  # 처음 보낸 때(상자 BLOCKED 동안 이미 보냈을 수 있다)
    here = w.pos[CLEANER_NAME]
    # 조금씩 움직이지만(멈춤 감시에 안 걸림) 시작점에 닿지 못한다
    n = 0
    while not _late(w, nxt) and w.now < t0 + 2 * limit:
        n += 1
        w.pos[CLEANER_NAME] = (here[0], here[1] + 0.06 * (n % 2))
        w.now += 0.4
        w.step()
    ev = _late(w, nxt)
    assert not w.events("GOAL_STALLED")
    assert len(ev) == 1 and f"not at the line start in {limit:.0f} s" in ev[0].detail
    assert t0 + limit <= w.now <= t0 + limit + 0.6
    assert _cancels(w, cmd.goal_id) and nxt in w.job.uncleaned and nxt not in w.job.queue


def test_a_resent_nav2_start_leg_keeps_the_first_time_limit():
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    first = w.job.nav_until
    # 결과 없이 거둔 goal(유실)은 같은 줄로 다시 보내도 상한을 새로 세지 않는다
    w.t._clean_lost(w.t._robots[CLEANER_NAME], cmd.goal_id)
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    w.now += 5.0
    leg2, cmd2 = _start_leg(w)
    assert leg2.line == leg.line and cmd2.goal_id != cmd.goal_id
    assert w.job.nav_until == first and first < w.now + w.params.clean_box_nav_s - 4.0


def test_a_stalled_nav2_start_leg_is_skipped_without_retries():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    while not _late(w, nxt) and w.now < 60.0:
        w.now += 0.4
        w.step()
    ev = _late(w, nxt)
    assert len(ev) == 1 and "no movement for 12 s on the way to the line start" in ev[0].detail
    assert w.events("GOAL_STALLED") and not w.events("GOAL_RETRY")
    assert not w.events("ROBOT_ISOLATED") and nxt in w.job.uncleaned


def test_a_blocked_nav2_start_leg_is_withdrawn_and_skipped():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    _blocked(w, w.params.clean_blocked_s + 0.3)
    assert _cancels(w, cmd.goal_id)
    ev = [e for e in w.events("CLEAN_LINE_UNCLEANED") if e.detail.startswith(f"line {nxt} (")]
    assert len(ev) == 1 and "blocked for" in ev[0].detail and nxt in w.job.uncleaned


def test_a_new_lap_forgets_the_box_nav_state():
    w = World(params=_nav())
    _boxed(w)
    job = w.job
    job.box_left.append((9.0, 9.0))
    job.box_stuck = 2
    assert job.box_nav
    w.t._clean_carry_lap(w.t._robots[CLEANER_NAME], job, w.now + 1.0)
    assert job.box_nav is False and job.box_left == [] and job.box_stuck == 0


def _stuck_in_gap(w, monkeypatch):
    """뒤가 막혀 상자 몸 틈에서 못 물러나는 상태(CLEAN_STUCK 1번)."""
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    monkeypatch.setattr(w.t._clean_plan, "clear", lambda pts: False)
    _blocked(w, 0.1)
    _blocked(w, 2.2, obstacle=(*w.at(a, b, 0.35), "unknown"))
    assert w.job.box_stuck == 1 and not _retreats(w)
    w.state[CLEANER_NAME] = "IDLE"
    return k


def test_with_no_stuck_limit_it_keeps_trying_to_back_out(monkeypatch):
    w = World(params=_box())
    _stuck_in_gap(w, monkeypatch)
    for _ in range(4):
        w.now += w.params.clean_retry_s
        w.step()
    assert w.job.box_stuck == 5 and not w.events("CLEAN_BOX_GIVE_UP")


def test_at_the_stuck_limit_backing_up_stops_and_no_other_line_is_given_up(monkeypatch):
    # 12-09 밤 사용자 결정: 상한에서는 막힌 다리의 줄만 포기한다(그 줄은 이미 못 닦음)
    w = World(params=_nav(clean_box_stuck_max=2))
    k = _stuck_in_gap(w, monkeypatch)
    nxt = w.job.queue[0]
    w.now += w.params.clean_retry_s
    w.step()
    assert w.job.box_stuck == 2 and not w.events("CLEAN_BOX_GIVE_UP")
    w.now += w.params.clean_retry_s
    w.step()
    give = w.events("CLEAN_BOX_GIVE_UP")
    assert len(give) == 1
    assert f"after 2 tries, line {k} is already left uncleaned, no other line given up" in give[0].detail
    assert w.job.uncleaned == [k] and w.job.queue[0] == nxt
    stuck = len(w.events("CLEAN_STUCK"))
    # 그 상자 틈에서는 더 물러나지 않고, 다음 줄 다리는 Nav2 goal로 간다
    assert w.job.leg is not None and w.job.leg.kind == LINE_NAV and w.job.leg.line == nxt
    for _ in range(3):
        w.now += w.params.clean_retry_s
        w.step()
    assert len(w.events("CLEAN_STUCK")) == stuck and w.job.box_stuck == 0


def test_a_successful_backup_resets_the_stuck_count():
    w = World(params=_box(clean_box_stuck_max=3))
    _in_box_back(w)
    back = _retreats(w)[0]
    w.job.box_stuck = 2
    w.pos[CLEANER_NAME] = w.job.leg.points[-1]
    w.t.on_retreat_result(CLEANER_NAME, back.goal_id, True)
    w.out += w.t.take_output()
    assert w.job.box_stuck == 0


# ---- 판 전 검토(Codex 12-09 저녁) 반영: 시작점 Nav2 goal 시간 상한 ----
def test_another_leg_in_between_does_not_restart_the_line_start_time_limit(monkeypatch):
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    first = w.job.nav_until
    t, job = w.t, w.job
    m = t._robots[CLEANER_NAME]
    # 운반 로봇을 만나 거두고 다른 다리(비키기 등)를 보낸 뒤 같은 줄로 돌아와도 상한은 그대로다
    t._clean_cancel(m, job)
    other = t._leg("yield", "clean_yield", [(m.x, m.y), (m.x + 0.1, m.y)], None)
    t._clean_send(m, job, other)
    w.out += t.take_output()
    t._clean_lost(m, job.goal_id)
    m.retry_at = 0.0
    w.now += 3.0
    leg2, _ = _start_leg(w)
    assert leg2.line == leg.line and w.job.nav_until == first


def test_reaching_the_start_without_a_result_clears_the_time_limit():
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt, limit = leg.line, w.params.clean_box_nav_s
    t, job = w.t, w.job
    m = t._robots[CLEANER_NAME]
    # 결과 없이 goal을 잃었지만 이미 시작점에 있다: 줄을 고정 경로로 보내고 기한은 지운다
    w.pos[CLEANER_NAME] = job.segs[nxt][0]
    t._clean_lost(m, cmd.goal_id)
    m.retry_at = 0.0
    w.step()
    assert job.leg.kind == LINE and job.leg.line == nxt and job.nav_until is None
    w.now += limit + 1.0
    w.step()
    assert not _late(w, nxt)


def test_a_deferred_line_gets_a_new_time_limit_when_it_comes_back(monkeypatch):
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    t, job = w.t, w.job
    m = t._robots[CLEANER_NAME]
    t._clean_cancel(m, job)
    job.queue.remove(nxt)
    t._clean_defer(m, job, nxt, "test")
    assert job.nav_until is None
    w.now += w.params.clean_box_nav_s + 1.0
    w.step()
    assert not _late(w, nxt)
    # 돌아와 다시 보내면 그때부터 새 기한이 선다(그사이 보낸 다른 줄은 거둔다)
    t._clean_cancel(m, job)
    job.leg = None
    job.retry_at = 0.0
    job.queue = [nxt] + [i for i in job.queue if i != nxt]
    if nxt in job.waiting:
        job.waiting.remove(nxt)
    m.retry_at = 0.0
    leg2, _ = _start_leg(w)
    assert leg2.line == nxt and job.nav_until == pytest.approx(w.now + w.params.clean_box_nav_s)


def test_standing_at_the_start_with_no_goal_when_the_limit_passes_is_not_a_skip():
    w = World(params=_nav())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    t, job = w.t, w.job
    m = t._robots[CLEANER_NAME]
    w.pos[CLEANER_NAME] = job.segs[nxt][0]
    t._clean_lost(m, cmd.goal_id)
    # 다음 처리 전에 기한이 지나도 이미 시작점이면 건너뛰지 않고 줄을 보낸다
    m.retry_at = job.nav_until + 1.0
    w.now = job.nav_until + 0.5
    w.step()
    w.now = m.retry_at
    w.step()
    assert not _late(w, nxt) and job.leg.kind == LINE and job.leg.line == nxt


# ---- 시작점 전에 막힌 줄은 바퀴 끝에 Nav2 goal로 한 번 더(clean_box_retry) ----
def _retry(**kw):
    return _nav(clean_box_retry=True, **kw)


def _ev(w, code, k):
    return [e for e in w.events(code) if e.detail.startswith(f"line {k}")]


def _failed_start(w):
    """상자로 막힌 뒤 다음 줄 시작점 Nav2 goal이 실패한 상태. (상자 줄, 실패한 줄)."""
    k, _, _ = _boxed(w)
    leg, cmd = _start_leg(w)
    w.finish(cmd.goal_id, False, "NAV_FAILED")
    return k, leg.line


def _lap_end(w):
    """남은 줄을 다 끝낸 것처럼 비우고 다음 다리를 받는다."""
    w.job.queue, w.job.waiting = [], []
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    w.step()


def test_the_retry_key_is_off_by_default():
    assert load_params().clean_box_retry is False


def test_with_retry_a_failed_start_waits_for_the_lap_end_instead_of_uncleaned():
    w = World(params=_retry())
    k, nxt = _failed_start(w)
    ev = _ev(w, "CLEAN_LINE_RETRY_LATER", nxt)
    assert len(ev) == 1 and "Nav2 goal to the line start failed (NAV_FAILED)" in ev[0].detail
    assert w.job.retry == [nxt] and nxt not in w.job.queue
    assert w.job.uncleaned == [k] and not _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")


def test_at_the_lap_end_the_retry_goes_by_nav2_and_then_cleans_the_line():
    w = World(params=_retry())
    _, nxt = _failed_start(w)
    _lap_end(w)
    assert len(_ev(w, "CLEAN_LINE_RETRY", nxt)) == 1 and w.job.stage != "back"
    leg = w.job.leg
    assert leg.kind == LINE_NAV and leg.target == f"clean_start_{nxt}"
    cmd = w.moves("nav_goal")[-1]
    start = w.job.segs[nxt][0]
    w.pos[CLEANER_NAME] = start
    w.finish(cmd.goal_id)
    w.step()
    assert w.job.leg.kind == LINE and w.job.leg.line == nxt
    w.pos[CLEANER_NAME] = w.job.segs[nxt][1]
    w.finish(w.moves("follow_path")[-1].goal_id)
    for _ in range(15):  # 도착 확인
        w.step()
    assert nxt in w.job.done and nxt not in w.job.uncleaned and w.job.retry == []


def test_a_retry_that_fails_again_is_left_uncleaned_and_not_tried_a_third_time():
    w = World(params=_retry())
    _, nxt = _failed_start(w)
    _lap_end(w)
    w.finish(w.moves("nav_goal")[-1].goal_id, False, "NAV_FAILED")
    ev = _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")
    assert len(ev) == 1 and "after the lap-end retry, box at (" in ev[0].detail
    assert ev[0].detail.endswith(")") and nxt in w.job.uncleaned and w.job.retry == []
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    w.step()
    assert w.job.stage == "back" and len(_ev(w, "CLEAN_LINE_RETRY", nxt)) == 1


def test_lap_end_retries_go_nearest_start_first():
    w = World(params=_retry())
    _, nxt = _failed_start(w)
    segs = w.job.segs
    here = w.pos[CLEANER_NAME]
    far = max((q for q in range(len(segs)) if q != nxt), key=lambda q: math.dist(here, segs[q][0]))
    w.job.retry = [far, nxt] if math.dist(here, segs[nxt][0]) < math.dist(here, segs[far][0]) else [nxt, far]
    near = min(w.job.retry, key=lambda q: math.dist(here, segs[q][0]))
    _lap_end(w)
    assert w.job.leg.line == near and w.job.retry == [q for q in (far, nxt) if q != near]


def test_a_line_blocked_on_the_way_to_its_start_waits_for_the_lap_end():
    w = World(params=_retry())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, -0.11)  # 시작점 0.11 m 앞(줄에 들어서기 전)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.3), "unknown"))
    assert len(_ev(w, "CLEAN_LINE_RETRY_LATER", k)) == 1
    assert w.job.retry == [k] and k not in w.job.uncleaned


def test_a_line_blocked_on_the_line_is_still_uncleaned_with_retry_on():
    w = World(params=_retry())
    k, a, b, line = _east(w)
    w.pos[CLEANER_NAME] = w.at(a, b, 0.3)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.45), "unknown"))
    assert w.job.uncleaned == [k] and w.job.retry == []


def test_with_retry_a_start_leg_blocked_within_arrival_goes_on_as_the_line():
    w = World(params=_retry())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    start = w.job.segs[nxt][0]
    w.pos[CLEANER_NAME] = (start[0], start[1] + 0.05)  # 도착 허용 안
    _blocked(w, w.params.clean_blocked_s + 0.3)
    assert _cancels(w, cmd.goal_id)
    assert not _ev(w, "CLEAN_LINE_RETRY_LATER", nxt) and not _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")
    w.state[CLEANER_NAME] = "MOVING"
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    w.step()
    assert w.job.leg.kind == LINE and w.job.leg.line == nxt


def test_a_refuge_keeps_the_lap_open_for_pending_retries():
    w = World(params=_retry())
    _, nxt = _failed_start(w)
    t, job, m = w.t, w.job, w.t._robots[CLEANER_NAME]
    job.queue, job.waiting, job.skipped, job.gaps = [], [], [], []
    job.homing, job.stage = True, "back"
    t._clean_leg_done(m, job, t._leg("bay_in", "P-1", [(0.12, 0.24), (0.12, 0.10)], None))
    w.out += t.take_output()
    assert job.refuge and not w.events("CLEAN_LAP_DONE") and job.retry == [nxt]


def test_a_lap_report_marks_pending_retries_uncleaned():
    w = World(params=_retry())
    _, nxt = _failed_start(w)
    w.t._clean_lap_report(w.t._robots[CLEANER_NAME], w.job, "at P-1")
    w.out += w.t.take_output()
    ev = _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")
    assert len(ev) == 1 and "the lap ended before its lap-end retry, box at (" in ev[0].detail
    assert w.job.retry == [] and nxt in w.job.uncleaned


def test_a_new_lap_forgets_the_retry_lines():
    w = World(params=_retry())
    _failed_start(w)
    job = w.job
    job.retried.append(3)
    w.t._clean_carry_lap(w.t._robots[CLEANER_NAME], job, w.now + 1.0)
    assert job.retry == [] and job.retried == []


def test_a_known_box_gap_on_the_way_to_the_start_waits_for_the_lap_end(monkeypatch):
    w = World(params=_retry())
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    # 시작점 Nav2 다리는 닿았고, 줄 차례에 알려진 상자 틈만 고정 경로를 막는다
    real = w.t._line_leg
    monkeypatch.setattr(w.t, "_line_leg", lambda m, job, q, boxes=True:
                        None if boxes and q == nxt else real(m, job, q, boxes=boxes))
    w.pos[CLEANER_NAME] = w.job.segs[nxt][0]
    w.finish(cmd.goal_id)
    for _ in range(20):
        if _ev(w, "CLEAN_LINE_RETRY_LATER", nxt):
            break
        w.step()
    assert len(_ev(w, "CLEAN_LINE_RETRY_LATER", nxt)) == 1
    assert "a known box gap blocks the way, box at (" in _ev(w, "CLEAN_LINE_RETRY_LATER", nxt)[0].detail
    assert w.job.retry == [nxt] and not _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")


def _known_box_gap(w, monkeypatch):
    """시작점 Nav2 다리가 닿은 뒤 그 줄의 고정 경로를 알려진 상자 틈만 막는다. 그 줄."""
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    real = w.t._line_leg
    monkeypatch.setattr(w.t, "_line_leg", lambda m, job, q, boxes=True:
                        None if boxes and q == nxt else real(m, job, q, boxes=boxes))
    w.pos[CLEANER_NAME] = w.job.segs[nxt][0]
    w.finish(cmd.goal_id)
    for _ in range(20):
        if _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (") or _ev(w, "CLEAN_LINE_RETRY_LATER", nxt):
            break
        w.step()
    return nxt


def test_with_retry_off_a_known_box_gap_keeps_the_old_wording(monkeypatch):
    w = World(params=_nav())
    nxt = _known_box_gap(w, monkeypatch)
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")
    assert ev.detail.split(" uncleaned: ")[1].startswith("a known box gap blocks the way, box at (")
    assert not w.events("CLEAN_LINE_RETRY_LATER")


def test_a_retried_line_blocked_by_a_known_box_gap_again_is_uncleaned(monkeypatch):
    w = World(params=_retry())
    nxt = _known_box_gap(w, monkeypatch)
    assert w.job.retry == [nxt]
    m = w.t._robots[CLEANER_NAME]
    if w.job.goal_id is not None:  # 같은 tick에 보낸 다음 줄 goal은 거둔다
        w.t._clean_lost(m, w.job.goal_id)
        w.job.leg = None
    w.job.retry, w.job.retried = [], [nxt]  # 바퀴 끝 재시도에서 시작점에 섰다
    w.job.queue, w.job.waiting = [nxt], []
    m.retry_at = 0.0
    w.step()
    [ev] = _ev(w, "CLEAN_LINE_UNCLEANED", f"{nxt} (")
    assert "a known box gap blocks the way after the lap-end retry, box at (" in ev.detail
    assert ev.detail.endswith(")") and nxt in w.job.uncleaned


# ---- 갇힘 상한은 막힌 다리의 줄만, Nav2 다리 바로 버림(clean_box_nav_quit) (12-09 밤 사용자 결정) ----
def _nav_stop_in_gap(w, monkeypatch, at_start=False):
    """상자 뒤 다음 줄 시작점 Nav2 다리가 아는 상자 몸 틈 안에서 BLOCKED로 선 상태(뒤는 막힘).

    at_start면 시작점 도착 허용 안에서 선다. (상자 줄, 다리 줄, 상자 점, 다리 MoveCmd).
    """
    k, a, b = _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    start = w.job.segs[nxt][0]
    here = (start[0], start[1] + 0.05) if at_start else w.pos[CLEANER_NAME]
    assert (math.dist(here, start) <= w.params.arrival_tolerance_m) == at_start
    box = (here[0] + 0.05, here[1])
    w.job.boxes.append(box)
    monkeypatch.setattr(w.t._clean_plan, "clear", lambda pts: False)
    w.pos[CLEANER_NAME] = here
    _blocked(w, w.params.clean_blocked_s + 0.3)
    w.state[CLEANER_NAME] = "IDLE"
    return k, nxt, box, cmd


def test_at_the_stuck_limit_a_line_waiting_for_the_lap_end_leaves_the_next_line_alone(monkeypatch):
    # boxr_5: 시작점 다리가 상자 몸 틈에서 서서 줄은 바퀴 끝으로 미뤘고, 못 물러남이 상한에 닿았다
    w = World(params=_retry(clean_box_stuck_max=2))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch)
    assert w.job.retry == [nxt] and w.job.box_stuck == 1
    after = w.job.queue[0]
    for _ in range(2):
        w.now += w.params.clean_retry_s
        w.step()
    [give] = w.events("CLEAN_BOX_GIVE_UP")
    assert f"line {nxt} already waits for the lap-end retry, no other line given up" in give.detail
    assert w.job.uncleaned == [k] and w.job.retry == [nxt] and w.job.queue[0] == after
    assert w.job.leg.kind == LINE_NAV and w.job.leg.line == after and w.job.box_line is None


def test_at_the_stuck_limit_a_blocked_line_still_in_the_queue_is_the_one_given_up(monkeypatch):
    # 시작점 도착 허용 안에서 선 다리는 줄로 이어 가려고 큐에 남는다
    w = World(params=_retry(clean_box_stuck_max=1))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch, at_start=True)
    assert nxt in w.job.queue and w.job.box_stuck == 1
    w.now += w.params.clean_retry_s
    w.step()
    [give] = w.events("CLEAN_BOX_GIVE_UP")
    assert f"after 1 tries, line {nxt} left uncleaned" in give.detail
    assert w.job.uncleaned == [k, nxt]


def test_a_finished_leg_forgets_the_blocked_line():
    w = World(params=_nav())
    k, a, b = _boxed(w)
    assert w.job.box_line == k
    leg, cmd = _start_leg(w)
    w.pos[CLEANER_NAME] = w.job.segs[leg.line][0]
    w.finish(cmd.goal_id)
    w.step()
    assert w.job.leg.kind == LINE and w.job.box_line is None


def test_the_nav_quit_key_is_off_by_default():
    assert load_params().clean_box_nav_quit is False


def test_with_nav_quit_a_start_leg_stopped_in_a_box_gap_is_dropped_without_backing_up(monkeypatch):
    w = World(params=_retry(clean_box_nav_quit=True, clean_box_stuck_max=3))
    k, nxt, box, cmd = _nav_stop_in_gap(w, monkeypatch)
    assert _cancels(w, cmd.goal_id)
    [quit] = _ev(w, "CLEAN_NAV_QUIT", nxt)
    assert f"from the box at ({box[0]:.3f}, {box[1]:.3f})" in quit.detail
    assert len(_ev(w, "CLEAN_LINE_RETRY_LATER", nxt)) == 1 and w.job.retry == [nxt]
    # 그 멈춤에서만 물러나지 않는다(바퀴 내내 그 상자 점을 빼지 않음)
    assert box not in w.job.box_left and w.job.box_stuck == 0
    w.step()
    assert w.job.leg.kind == LINE_NAV and w.job.leg.line == w.job.queue[0] != nxt
    assert w.job.box_quit is False
    w.state[CLEANER_NAME] = "MOVING"  # 다음 다리가 틈 밖으로 데려간다
    here = w.pos[CLEANER_NAME]
    for i in range(1, 4):
        w.pos[CLEANER_NAME] = (here[0] - 0.05 * i, here[1] - 0.05 * i)
        w.now += w.params.clean_retry_s
        w.step()
    assert not w.events("CLEAN_STUCK") and not _retreats(w) and not w.events("CLEAN_BOX_GIVE_UP")


def test_with_nav_quit_off_the_same_stop_still_backs_up_first(monkeypatch):
    w = World(params=_retry(clean_box_stuck_max=3))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch)
    assert not w.events("CLEAN_NAV_QUIT") and w.job.box_stuck == 1 and box not in w.job.box_left


def test_nav_quit_does_nothing_without_the_lap_end_retry(monkeypatch):
    w = World(params=_nav(clean_box_nav_quit=True, clean_box_stuck_max=3))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch)
    assert not w.events("CLEAN_NAV_QUIT") and w.job.box_stuck == 1 and nxt in w.job.uncleaned


def test_with_nav_quit_a_stop_within_arrival_still_goes_on_as_the_line(monkeypatch):
    w = World(params=_retry(clean_box_nav_quit=True))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch, at_start=True)
    assert not w.events("CLEAN_NAV_QUIT") and box not in w.job.box_left and nxt in w.job.queue


def test_with_nav_quit_a_stop_outside_any_known_gap_is_a_plain_retry():
    w = World(params=_retry(clean_box_nav_quit=True))
    _boxed(w)
    leg, cmd = _start_leg(w)
    nxt = leg.line
    _blocked(w, w.params.clean_blocked_s + 0.3)
    assert not w.events("CLEAN_NAV_QUIT") and w.job.retry == [nxt] and w.job.box_nav


def test_after_nav_quit_a_later_stop_in_the_same_gap_backs_up_again(monkeypatch):
    # 검토 반영(판 전): 버린 다리 다음 다리가 계획 실패로 끝나면 그 자리에서 다시 물러나기를 본다
    w = World(params=_retry(clean_box_nav_quit=True, clean_box_stuck_max=3))
    k, nxt, box, _ = _nav_stop_in_gap(w, monkeypatch)
    w.step()
    leg = w.job.leg
    assert leg.kind == LINE_NAV and leg.line != nxt
    cmd = w.moves("nav_goal")[-1]
    w.finish(cmd.goal_id, False, "NAV_FAILED")
    w.now += w.params.clean_retry_s
    w.step()
    assert w.events("CLEAN_STUCK") and w.job.box_stuck == 1
