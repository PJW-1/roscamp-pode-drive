"""가장자리 한 바퀴(계획 6-1): 줄을 다 쓴 뒤 벽을 따라가는 다리, 다리 사이 규칙, 가장자리에서 멈추면 후진.

교통 층(ZoneTraffic)만 v7 지도로 세우고 보고와 결과를 손으로 넣는다(test_zone_cleaning의 World).
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest

from fleet_core.common.commands import CancelCmd, MoveCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import BACK, BAY_IN, EDGE, EDGE_BACK, LINES
from test_zone_cleaning import CLEANER_NAME, World


def _world(starts=None):
    """가장자리 한 바퀴를 켠 세계(기본 파일은 clean_edge_every 0 = 끔)."""
    return World(starts, params=replace(load_params(), clean_edge_every=1))


def test_the_fleet_edge_gap_moves_the_edge_legs_off_the_wall():
    """clean_edge_gap_m을 주면 가장자리 다리가 그 틈으로 짜이고 줄은 그대로다."""
    base = _world().t._clean_plan
    gap4 = World(params=replace(load_params(), clean_edge_every=1, clean_edge_gap_m=0.04)).t._clean_plan
    assert base.params.edge_gap_m == 0.03 and gap4.params.edge_gap_m == 0.04
    assert gap4.lines == base.lines
    assert len(gap4.edges) == len(base.edges) == 4
    box = gap4.grid.box

    def nearest_wall(edges):
        return min(min(p[0] - box[0], box[2] - p[0], p[1] - box[1], box[3] - p[1])
                   for leg in edges for p in leg)

    # 벽 선 위 점은 몸 중심이 벽에서 몸 반폭 + 틈
    half = gap4.cov.body_half_width()
    assert math.isclose(nearest_wall(base.edges), half + 0.03, abs_tol=1e-3)
    assert math.isclose(nearest_wall(gap4.edges), half + 0.04, abs_tol=1e-3)


def test_the_fleet_corner_radius_rounds_the_wall_corner_of_the_edge_leg():
    """clean_edge_corner_radius_m(gap4 계획 8.2)을 주면 2번 다리의 벽-벽 모서리 점만 원호로.
    기본 0은 그대로."""
    base = replace(load_params(), clean_edge_every=1, clean_edge_gap_m=0.04)
    gap4 = World(params=base).t._clean_plan
    arc = World(params=replace(base, clean_edge_corner_radius_m=0.12)).t._clean_plan
    assert gap4.params.edge_corner_radius_m == 0.0 and arc.params.edge_corner_radius_m == 0.12
    corner = (1.884, 0.096)
    assert any(math.dist(p, corner) < 1e-3 for p in gap4.edges[2])
    assert not any(math.dist(p, corner) < 1e-3 for p in arc.edges[2])
    assert arc.lines == gap4.lines
    assert [arc.edges[k] for k in (0, 1, 3)] == [gap4.edges[k] for k in (0, 1, 3)]


def _lines_done(w):
    """나가기를 끝내고 줄을 모두 쓴 것으로 둔다. 다음 tick에 가장자리로 간다."""
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.report()
    w.finish(out.goal_id)
    job = w.job
    assert job.stage == LINES
    job.done, job.queue = list(range(len(job.segs))), []
    return job


def _edge_sent(w):
    return [e for e in w.events("CLEAN_SENT") if e.detail.startswith("edge ")]


def _retreats(w):
    return [o for o in w.out if isinstance(o, RetreatCmd) and o.robot == CLEANER_NAME]


def _drive(w, cmd):
    """보낸 다리 끝에 서서 성공으로 끝낸다."""
    w.pos[CLEANER_NAME] = cmd.path[-1][:2] if cmd.path else (cmd.x, cmd.y)
    w.report()
    w.finish(cmd.goal_id)


def _mid_edge(pts):
    """가장자리 선 위(재연결 점이 아닌) 가운데 점."""
    a, b = pts[1], pts[2]
    return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)


def _walk(w, path, stop):
    """보낸 경로를 따라 0.01 m씩 걸어 stop에서 선다(자세 튐 경고가 나지 않게)."""
    w.state[CLEANER_NAME] = "MOVING"
    pts = [p[:2] for p in path]
    for a, b in zip(pts, pts[1:], strict=False):
        n = max(1, math.ceil(math.dist(a, b) / 0.01))
        for i in range(1, n + 1):
            q = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            if math.dist(q, stop) < 0.006:
                w.pos[CLEANER_NAME] = stop
                w.step()
                return
            w.pos[CLEANER_NAME] = q
            w.step()
    raise AssertionError(f"{stop} is not on the path")


# ---- 줄을 다 쓰면 가장자리 다리를 차례로 보내고 끝나면 집으로 ----
def test_after_the_lines_the_cleaner_follows_the_walls_then_goes_home():
    w = _world()
    job = _lines_done(w)
    plan = w.t._clean_plan
    assert plan.edges
    for k in range(len(plan.edges)):
        w.step()
        assert job.stage == EDGE and job.leg.kind == EDGE and job.leg.line == k
        cmd = w.moves()[-1]
        assert cmd.mode == "follow_path"
        # 보낸 경로의 꼬리는 계획한 가장자리 다리 그대로다
        tail = [p[:2] for p in cmd.path[-len(plan.edges[k]):]]
        assert all(math.dist(p, q) < 1e-9 for p, q in zip(tail, plan.edges[k], strict=True))
        _drive(w, cmd)
        assert k in job.edge_done
    w.step()
    assert w.events("CLEAN_EDGE_DONE") and job.stage == BACK
    assert len(_edge_sent(w)) == len(plan.edges)


# ---- 실물 12-04 판 설정(clean_edge_every 1, clean_max_laps 1): 가장자리 뒤 집에 서고 다음 바퀴 없음 ----
@pytest.mark.parametrize(("gap", "corner"), [(0.03, 0.0), (0.04, 0.0), (0.04, 0.12)])
def test_one_lap_with_the_edge_ends_at_home_and_starts_no_second_lap(gap, corner):
    w = World(params=replace(load_params(), clean_edge_every=1, clean_max_laps=1,
                             clean_edge_gap_m=gap, clean_edge_corner_radius_m=corner))
    job = _lines_done(w)
    plan = w.t._clean_plan
    finished = set()
    for _ in range(200):
        w.step()
        if w.events("CLEAN_LAP_DONE"):
            break
        cmds = [o for o in w.out if isinstance(o, (MoveCmd, RetreatCmd)) and o.robot == CLEANER_NAME
                and o.goal_id not in finished]
        for cmd in cmds:
            finished.add(cmd.goal_id)
            if isinstance(cmd, RetreatCmd) and not cmd.path:
                w.pos[CLEANER_NAME] = w.site.node_pose(job.home)
            else:
                w.pos[CLEANER_NAME] = cmd.path[-1][:2] if cmd.path else (cmd.x, cmd.y)
            w.report()
            w.finish(cmd.goal_id)
    assert w.events("CLEAN_EDGE_DONE") and len(_edge_sent(w)) == len(plan.edges)
    assert len(w.events("CLEAN_LAP_DONE")) == 1
    n = len(w.moves())
    for _ in range(20):
        w.step()
    assert len(w.events("CLEAN_LAP_START")) == 1 and len(w.moves()) == n
    assert len(w.events("CLEAN_LAPS_END")) == 1


# ---- 못 한 줄이 남은 바퀴도 가장자리를 돈 뒤 다음 바퀴를 그 줄부터 ----
def test_a_lap_with_skipped_lines_follows_the_walls_before_the_next_lap():
    w = _world()
    job = _lines_done(w)
    job.done, job.skipped = job.done[1:], [0]
    plan = w.t._clean_plan
    for _ in range(len(plan.edges)):
        w.step()
        _drive(w, w.moves()[-1])
    w.step()
    assert w.events("CLEAN_EDGE_DONE") and "skipped [0]" in w.events("CLEAN_LAP_DONE")[0].detail
    assert job.lap == 2 and job.stage == LINES and job.edge_lap == 1


# ---- clean_edge_every 0이면 가장자리를 돌지 않는다(지금과 같음) ----
def test_edge_every_zero_goes_home_after_the_lines():
    w = World(params=replace(load_params(), clean_edge_every=0))
    job = _lines_done(w)
    w.step()
    assert job.stage == BACK and not _edge_sent(w) and not w.events("CLEAN_EDGE_DONE")


def test_edge_every_two_skips_the_first_lap():
    w = World(params=replace(load_params(), clean_edge_every=2))
    job = _lines_done(w)
    assert job.lap == 1
    w.step()
    assert job.stage == BACK and not _edge_sent(w)
    job.lap = 2
    assert w.t._edge_due(job)
    job.edge_lap = 2
    assert not w.t._edge_due(job)


def test_the_default_is_off():
    assert load_params().clean_edge_every == 0


def test_by_default_the_lap_goes_home_after_the_lines():
    w = World()
    job = _lines_done(w)
    w.step()
    assert job.stage == BACK and not _edge_sent(w) and not w.events("CLEAN_EDGE_DONE")


# ---- 다리는 줄과 같이 지나는 지점을 쥔다 ----
def test_an_edge_leg_holds_the_nodes_it_passes():
    w = _world()
    _lines_done(w)
    w.step()
    leg = w.job.leg
    assert leg.kind == EDGE
    held = set(w.t.grants.nodes_of(CLEANER_NAME))
    assert set(leg.nodes) <= held


# ---- 운반 로봇과 겹치면 줄처럼 기다렸다가 미룬다 ----
def test_an_edge_leg_waits_for_a_transport_standing_near_then_defers():
    w = _world({"pode1": "P-2", CLEANER_NAME: "P-1"})
    job = _lines_done(w)
    first = w.t._clean_plan.edges[0]
    w.pos["pode1"] = _mid_edge(first)
    for _ in range(30):
        w.step()
    waits = w.events("CLEAN_LINE_WAIT")
    assert waits and waits[0].detail.startswith("edge 0: pode1 stands near")
    assert not _edge_sent(w) and job.stage == EDGE
    for _ in range(round(w.params.clean_wait_max_s / 0.1) + 5):
        w.step()
    assert [e for e in w.events("CLEAN_LINE_DEFERRED") if e.detail.startswith("edge 0")]


# ---- 가장자리 선 위에서 멈추면 지나온 선을 따라 재연결 점까지 후진한 뒤 잇는다 ----
def _on_the_edge(w):
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    pts = w.t._clean_plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    assert w.t._clean_plan.on_edge(w.pos[CLEANER_NAME]) and job.leg.kind == EDGE
    return job, cmd, pts


def test_blocked_on_the_edge_backs_off_along_the_edge_then_tries_again():
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    w.state[CLEANER_NAME] = "BLOCKED"
    for _ in range(round((w.params.clean_blocked_s + 0.3) / 0.1)):
        w.step()
    assert [o for o in w.out if isinstance(o, CancelCmd) and o.goal_id == cmd.goal_id]
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK
    path = [p[:2] for p in back[-1].path]
    # 지금 자리에서 지나온 가장자리 선을 거꾸로 따라 재연결 점(다리 시작)까지
    assert math.dist(path[0], w.pos[CLEANER_NAME]) < 1e-9
    assert math.dist(path[-1], pts[0]) < 1e-9
    assert any(e.detail.startswith("edge 0") for e in w.events("CLEAN_LINE_DEFERRED"))
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.t.on_move_result(CLEANER_NAME, back[-1].goal_id, True, "")
    w.out += w.t.take_output()
    assert job.edge_trail is None and job.leg is None


def test_a_transport_meeting_it_on_the_edge_makes_it_back_off_first():
    w = _world({"pode1": "P-2", CLEANER_NAME: "P-1"})
    job, cmd, pts = _on_the_edge(w)
    m, other = w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    assert w.t._clean_make_way(m, other, "test")
    w.out += w.t.take_output()
    assert [o for o in w.out if isinstance(o, CancelCmd) and o.goal_id == cmd.goal_id]
    # 비킨 뒤 가장자리 선 위에 선 채 다른 다리를 보내지 않고 먼저 후진한다
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK
    assert math.dist(back[-1].path[-1][:2], pts[0]) < 1e-9
    # 물러나는 동안 다시 만나도 후진을 거두지 않는다
    assert w.t._clean_make_way(m, other, "again")
    assert job.leg.kind == EDGE_BACK
    # 다리는 바퀴 목록 맨 앞으로 돌아간다
    assert job.edge_queue[0] == 0


def test_a_transport_right_beside_it_on_the_edge_gets_the_back_off_not_a_tuck():
    w = _world({"pode1": "P-2", CLEANER_NAME: "P-1"})
    job, cmd, pts = _on_the_edge(w)
    m, other = w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    x, y = w.pos[CLEANER_NAME]
    other.x, other.y = x, y + 0.20  # 띠 안(몸 반지름 + 띠 반폭)
    assert not w.t._clear_of(m, other)
    assert w.t._clean_make_way(m, other, "test")
    w.out += w.t.take_output()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK and job.tuck is None
    assert any("backs off the edge" in e.detail for e in w.events("CLEAN_YIELD"))


def test_going_home_from_the_edge_backs_off_first():
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    m = w.t._robots[CLEANER_NAME]
    assert w.t._clean_go_home(m, job, "test")
    w.out += w.t.take_output()
    assert _retreats(w) and job.leg.kind == EDGE_BACK and job.homing
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.t.on_move_result(CLEANER_NAME, _retreats(w)[-1].goal_id, True, "")
    w.out += w.t.take_output()
    w.step()
    assert job.leg.kind == BACK


def test_reaching_home_from_the_edge_with_edge_legs_left_keeps_the_lap():
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    m = w.t._robots[CLEANER_NAME]
    assert w.t._clean_go_home(m, job, "test")
    w.out += w.t.take_output()
    job.edge_trail = None  # 물러나기는 끝난 것으로 둔다
    job.leg, job.goal_id, job.stage, job.homing = None, None, BAY_IN, True
    w.t._clean_leg_done(m, job, w.t._leg(BAY_IN, "home", [pts[0], pts[0]], None))
    w.out += w.t.take_output()
    assert not w.events("CLEAN_LAP_DONE") and w.events("CLEAN_AT_HOME")
    assert job.edge_queue or job.edge_waiting


def test_a_way_back_that_fails_the_sweep_stands_still_as_stuck(monkeypatch):
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    monkeypatch.setattr(w.t._clean_plan, "edge_clear", lambda pts: False)
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    w.step()
    assert not _retreats(w)
    assert any("back off the edge" in e.detail for e in w.events("CLEAN_STUCK"))


def test_a_blocked_back_off_is_reported_stuck():
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    w.step()
    assert job.leg.kind == EDGE_BACK
    w.state[CLEANER_NAME] = "BLOCKED"
    for _ in range(round((w.params.clean_blocked_s + 0.3) / 0.1)):
        w.step()
    assert any("back off the edge" in e.detail for e in w.events("CLEAN_STUCK"))


def test_a_failed_back_off_is_reported_stuck_and_tried_again():
    w = _world()
    job, cmd, pts = _on_the_edge(w)
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    w.step()
    back = _retreats(w)
    assert back
    w.t.on_move_result(CLEANER_NAME, back[-1].goal_id, False, "NAV_ABORTED")
    w.out += w.t.take_output()
    assert w.events("CLEAN_STUCK") and job.edge_trail is not None
    for _ in range(round((w.params.clean_retry_s + 0.5) / 0.1)):
        w.step()
    assert len(_retreats(w)) == 2


def test_stopped_at_the_join_point_needs_no_back_off():
    w = _world()
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    w.pos[CLEANER_NAME] = w.t._clean_plan.edges[0][0]
    w.report()
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    w.step()
    # 후진하지 않고 다음 다리로 간다
    assert not _retreats(w) and job.leg.kind == EDGE and job.leg.line == 1



# ---- 가장자리 다리가 벽 쪽(선 위)에서 성공으로 끝나면 끝 재연결 점까지 짧게 앞으로 마친다 ----
def _short_of_the_corner(w, back_m):
    """다리 0을 보내고, 가장자리 선 끝 모퉁이 back_m 앞에서 성공으로 끝낸다. pts는 출구 꼬리 앞까지의 다리."""
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    plan = w.t._clean_plan
    pts = plan.edges[0][:len(plan.edges[0]) - len(plan.exits[0])]
    a, b = pts[-3], pts[-2]
    t = 1 - back_m / math.dist(a, b)
    stop = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    assert w.t._clean_plan.on_edge(stop)
    assert math.dist(stop, pts[-1]) <= w.params.arrival_tolerance_m
    w.pos[CLEANER_NAME] = stop
    w.report()
    w.finish(cmd.goal_id)
    return job, cmd, pts, stop


def test_an_edge_leg_that_ends_on_the_wall_side_finishes_forward_to_the_join_point():
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    assert 0 not in job.edge_done and job.edge_trail is not None
    w.step()
    end = w.moves()[-1]
    # 가장자리를 거꾸로 되짚지 않고, 남은 계획 경로(모퉁이, 재연결 점)를 따라 앞으로 가는 짧은 다리
    assert not _retreats(w)
    assert end.goal_id != cmd.goal_id and end.mode == "follow_path"
    assert job.leg.kind == EDGE and job.leg.line == 0
    path = [p[:2] for p in end.path]
    want = [stop, pts[-2], pts[-1], *w.t._clean_plan.exits[0]]
    assert len(path) == len(want)
    assert all(math.dist(p, q) < 1e-9 for p, q in zip(path, want, strict=True))
    _drive(w, end)
    assert 0 in job.edge_done and job.edge_trail is None
    assert len([e for e in w.events("CLEAN_EDGE_LEG_DONE") if e.detail.startswith("edge 0")]) == 1
    w.step()
    assert job.leg.kind == EDGE and job.leg.line == 1


def test_right_at_the_corner_it_backs_off_along_the_edge_and_counts_the_leg():
    """모퉁이 1 cm 안이면 둥글린 dip을 쓸 수 없어(쓸기 검사) 지나온 선을 거꾸로 물러난다."""
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.005)
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK
    assert w.events("CLEAN_EDGE_BACK")
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.t.on_move_result(CLEANER_NAME, back[-1].goal_id, True, "")
    w.out += w.t.take_output()
    assert 0 in job.edge_done and job.edge_trail is None and job.edge_end is None


def test_the_back_off_keeps_the_wall_clearance_of_a_move_not_the_edge_line():
    """물러나기는 쓸지 않는다: 지나온 꼭짓점을 벽에서 원 검사 거리(몸 반지름 + 벽 여유)까지 떼어 따른다.
    12-01 Gazebo 판에서 후진 RPP가 가장자리 선(벽 틈 3 cm) 위 90도 모퉁이를 돌며 벽 쪽으로 약 3 cm
    넘어가 남쪽 벽에 닿았다(보고서 11.5.2, 11.7.2)."""
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.005)
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK
    plan = w.t._clean_plan
    path = [p[:2] for p in back[-1].path]
    assert math.dist(path[0], stop) < 1e-9 and math.dist(path[-1], pts[0]) < 1e-9
    reach = plan.grid.solid_reach
    assert all(plan.cov._wall(plan.grid.box, p) >= reach - 1e-9 for p in path[1:])
    # 지나온 선의 꼭짓점 차례는 그대로다(모퉁이를 거꾸로 돈다)
    assert len(path) == len([stop, *pts[-3::-1]])
    assert plan.edge_clear(path)


def test_the_v7_edge_2_back_offs_of_the_gazebo_runs_clear_the_south_corner():
    """11.5 판 여섯에서 edge 2가 멈춘 자리(동쪽 벽 dip, 관제가 본 자세)에서 물러나는 길: 남동 모퉁이와
    남쪽 벽 꼭짓점은 벽에서 원 검사 거리 이상 떨어지고, 쓸기 검사를 지난다."""
    w = _world()
    plan = w.t._clean_plan
    trail = plan.edges[2][:len(plan.edges[2]) - len(plan.exits[2])]  # 출구 꼬리 앞까지
    reach = plan.grid.solid_reach
    for here in ((1.8903, 0.2519), (1.8933, 0.2571), (1.8979, 0.2550), (1.8950, 0.2374),
                 (1.8985, 0.2472), (1.8990, 0.2533)):
        assert plan.on_edge(here)
        path = plan.back_path(here, trail[-2::-1])
        assert plan.edge_clear(path), here
        assert math.dist(path[-1], trail[0]) < 1e-9
        assert all(plan.cov._wall(plan.grid.box, p) >= reach - 1e-9 for p in path[2:]), (here, path)


def test_a_finishing_leg_given_up_for_a_transport_counts_the_edge_once_and_backs_off():
    """마치는 다리 중에 비켜 주면 다리를 다시 돌지 않는다: 한 번만 세고 선을 거꾸로 물러난다."""
    w = _world({"pode1": "P-2", CLEANER_NAME: "P-1"})
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    w.step()
    assert job.leg.kind == EDGE and job.leg.target == "clean_edge_end"
    m, other = w.t._robots[CLEANER_NAME], w.t._robots["pode1"]
    assert w.t._clean_make_way(m, other, "test")
    w.out += w.t.take_output()
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK
    assert 0 not in job.edge_queue and job.edge_done.count(0) == 1 and job.edge_end is None
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.t.on_move_result(CLEANER_NAME, back[-1].goal_id, True, "")
    w.out += w.t.take_output()
    assert job.edge_done.count(0) == 1 and job.edge_trail is None


def test_a_failed_finishing_leg_counts_the_edge_once_and_backs_off():
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    w.step()
    end = w.moves()[-1]
    w.finish(end.goal_id, False, "NAV_ABORTED")
    assert job.edge_done.count(0) == 1 and 0 not in job.edge_queue and job.edge_end is None
    w.step()
    back = _retreats(w)
    assert back and job.leg.kind == EDGE_BACK


def test_a_finishing_leg_that_still_stops_on_the_edge_counts_once_and_backs_off():
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    w.step()
    end = w.moves()[-1]
    w.finish(end.goal_id)  # 성공했지만 아직 가장자리 선 위(stop)
    assert job.edge_done.count(0) == 1 and job.edge_trail is not None
    w.step()
    assert _retreats(w) and job.leg.kind == EDGE_BACK


def test_a_blocked_finishing_leg_is_not_deferred_again():
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    w.step()
    w.state[CLEANER_NAME] = "BLOCKED"
    for _ in range(round((w.params.clean_blocked_s + 0.3) / 0.1)):
        w.step()
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.edge_done.count(0) == 1 and 0 not in job.edge_waiting + job.edge_queue
    assert job.edge_end is None and _retreats(w) and job.leg.kind == EDGE_BACK


def test_off_the_edge_before_the_finishing_leg_counts_the_edge():
    w = _world()
    job, cmd, pts, stop = _short_of_the_corner(w, 0.04)
    w.pos[CLEANER_NAME] = pts[-1]  # 다음 보고가 이미 재연결 점
    w.step()
    assert job.edge_done.count(0) == 1 and job.edge_end is None
    # 같은 tick에 다음 다리가 나가고, 지나온 선은 그 다리의 것이다
    assert job.leg.kind == EDGE and job.leg.line == 1
    assert job.edge_trail == tuple(w.t._clean_plan.edges[1])
