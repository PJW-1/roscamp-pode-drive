"""청소 로봇 정적 장애물 앞 행동(TT-75).

설계 docs/design_cleaner_static_obstacle_2026-12-03.md 3절.
clean_static_obstacle을 켜면: 줄 · 가장자리 다리의 BLOCKED는 우회 없이
clean_obstacle_wait_s 기다린 뒤 미루고 CLEAN_OBSTACLE을 낸다.
장애물 점을 이번 바퀴 동안 기억해 다음 다리가 둘러 가고, 그 둘레를 지나는
줄은 보내지 않고 미룬다. NO_PROGRESS로 끝난 다리는 세지 않고 CLEAN_NO_PROGRESS를 낸 뒤 서 있는다.
끄면(기본) 지금과 같다. 교통 층만 v7 지도로 세운다(test_zone_cleaning의 World).
"""
from __future__ import annotations

import math
from dataclasses import replace

from fleet_core.common.commands import CancelCmd
from fleet_core.common.params import load_params
from fleet_core.coverage import body_half_width
from fleet_core.fleet_map.geometry import point_segment_distance
from fleet_core.traffic.zone.cleaning import EDGE, EDGE_BACK
from test_zone_clean_edge import _lines_done, _mid_edge, _retreats, _walk
from test_zone_cleaning import CLEANER_NAME, World, _blocked


def _on(**extra):
    return replace(load_params(), clean_static_obstacle=True, **extra)


def _world(starts=None, **extra):
    return World(starts, params=_on(**extra))


def _cancels(w, goal_id):
    return [o for o in w.out if isinstance(o, CancelCmd) and o.goal_id == goal_id]


def _gap(q, pts):
    return min(point_segment_distance(q, a, b) for a, b in zip(pts, pts[1:], strict=False))


# 둘러 가는 길이 장애물 점에서 떨어질 거리: 몸 반폭 + 옆 여유 0.02 m
SAFE_M = body_half_width() + 0.02


# ---- 기본값: 끔, 10 s, 0.15 m ----
def test_defaults_are_off():
    p = load_params()
    assert p.clean_static_obstacle is False
    assert p.clean_obstacle_wait_s == 10.0
    assert p.clean_obstacle_reach_m == 0.15


# ---- 켬: 줄 다리는 우회 없이 10 s 기다린 뒤 미루고 알린다 ----
def test_on_a_blocked_line_waits_then_defers_without_a_detour():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    seen = w.at(a, b, 0.2)
    _blocked(w, 2.3, obstacle=(*seen, "unknown"))
    assert not _cancels(w, line.goal_id) and not w.events("CLEAN_DETOUR")
    _blocked(w, 7.5, obstacle=(*seen, "unknown"))
    assert not _cancels(w, line.goal_id)
    _blocked(w, 0.5, obstacle=(*seen, "unknown"))
    assert _cancels(w, line.goal_id)
    assert not w.moves("nav_goal") and not w.events("CLEAN_DETOUR")
    assert any(e.detail.startswith(f"line {k} (1)") for e in w.events("CLEAN_LINE_DEFERRED"))
    [note] = w.events("CLEAN_OBSTACLE")
    assert note.level == "WARN"
    assert note.detail == (f"line {k}: obstacle at ({seen[0]:.2f}, {seen[1]:.2f}) for 10 s, "
                           f"deferred (1)")
    assert w.job.obstacles == [seen]


def test_on_without_a_reported_point_nothing_is_remembered():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 10.3)
    assert any(e.detail == f"line {k}: obstacle ahead, no point reported, for 10 s, deferred (1)"
               for e in w.events("CLEAN_OBSTACLE"))
    assert w.job.obstacles == []


def test_on_the_wait_ends_when_the_robot_drives_on():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 6.0, obstacle=(*w.at(a, b, 0.2), "unknown"))
    w.state[CLEANER_NAME] = "MOVING"
    for i in range(60):
        w.pos[CLEANER_NAME] = w.at(a, b, 0.1 + 0.002 * i)
        w.step()
    assert not _cancels(w, line.goal_id) and not w.events("CLEAN_OBSTACLE")
    assert not w.events("CLEAN_LINE_DEFERRED")


def test_on_a_transport_in_the_way_keeps_the_two_second_deferral():
    w = World({"pode1": "P-2", CLEANER_NAME: "P-1"}, params=_on())
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    w.pos["pode1"] = w.at(a, b, 0.3)
    w.state["pode1"] = "MOVING"
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.2), "unknown"))
    assert any(f"line {k} (1): blocked for 2 s by pode1" in e.detail
               for e in w.events("CLEAN_LINE_DEFERRED"))
    assert not w.events("CLEAN_OBSTACLE")


# ---- 기억한 장애물: 그 둘레를 지나는 줄은 미루고, 다른 다리는 둘러 간다 ----
def test_on_lines_near_a_remembered_obstacle_are_deferred_and_legs_go_around():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    seen = w.at(a, b, 0.2)
    queue = list(w.job.queue)
    _blocked(w, 10.3, obstacle=(*seen, "unknown"))
    reach = w.params.clean_obstacle_reach_m
    segs = w.job.segs
    near = [i for i in queue if point_segment_distance(seen, *segs[i]) <= reach]
    assert near
    sent_line = w.job.leg.line
    assert sent_line not in near
    # 보낸 줄 앞에 있던, 둘레를 지나는 줄은 보내지 않고 미뤘다
    for i in queue[:queue.index(sent_line)]:
        if i in near:
            assert any(e.detail == f"line {i}: near obstacle at ({seen[0]:.2f}, {seen[1]:.2f}), "
                       "deferred (1)" for e in w.events("CLEAN_OBSTACLE")), i
            assert i in w.job.waiting
    sent = w.moves()[-1]
    assert sent.goal_id != line.goal_id
    pts = [p[:2] for p in sent.path]
    assert math.dist(pts[0], w.pos[CLEANER_NAME]) < 1e-6
    # 안전: 출발점부터 경로의 모든 점이 장애물 점에서 몸 반폭 + 여유
    # (감지 띠 반폭 0.076 m) 넘게 떨어진다
    assert _gap(seen, pts) >= SAFE_M


# 2회차 검토: 이미 몸 반폭 + 여유 안에 서 있으면 갇혀 모든 다리를 미루지 않고, 지금보다 다가가지 않는 길로 간다
def test_on_a_leg_starting_inside_the_safe_radius_does_not_come_closer():
    w = _world()
    k, a, b, line = w.to_line()
    seen = w.at(a, b, 0.2)
    ux, uy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(ux, uy)
    d0 = 0.05
    w.pos[CLEANER_NAME] = (seen[0] - d0 * ux / n, seen[1] - d0 * uy / n)
    before = len(w.moves())
    _blocked(w, 10.3, obstacle=(*seen, "unknown"))
    assert len(w.moves()) > before
    sent = w.moves()[-1]
    assert sent.goal_id != line.goal_id
    pts = [p[:2] for p in sent.path]
    assert math.dist(pts[0], w.pos[CLEANER_NAME]) < 1e-6
    # 칸 반(0.0125 m) 오차만 허용
    assert _gap(seen, pts) >= d0 - 0.0125 - 1e-9


def test_on_the_remembered_points_are_forgotten_when_deferred_lines_come_back():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 10.3, obstacle=(*w.at(a, b, 0.2), "unknown"))
    job = w.job
    assert job.obstacles and job.waiting == [k]
    # 지금 다리를 끝내고 큐를 비우면 미룬 줄 k를 다시 넣으며 기억한 점을 지운다
    cur = w.moves()[-1]
    w.state[CLEANER_NAME] = "IDLE"
    w.pos[CLEANER_NAME] = cur.path[-1][:2]
    w.report()
    job.queue = []
    w.finish(cur.goal_id)
    w.now = max(w.now, job.retry_at) + 0.01
    for _ in range(100):
        w.step()
        if job.leg is not None and job.leg.line == k:
            break
    assert job.leg.line == k and job.obstacles == []


def test_on_a_new_lap_forgets_the_points():
    w = _world()
    job = w.job
    job.obstacles = [(1.0, 1.0)]
    w.step()
    assert job.lap == 1 and job.obstacles == []


# ---- 켬: 가장자리 다리도 10 s 기다린 뒤 미루고 물러난다 ----
def test_on_a_blocked_edge_waits_then_defers_and_backs_off():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    pts = w.t._clean_plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    assert job.leg.kind == EDGE
    here = w.pos[CLEANER_NAME]
    seen = (here[0] - 0.1, here[1])
    _blocked(w, 2.5, obstacle=(*seen, "unknown"))
    assert not _cancels(w, cmd.goal_id)
    _blocked(w, 8.0, obstacle=(*seen, "unknown"))
    assert _cancels(w, cmd.goal_id)
    assert any(e.detail.startswith("edge 0 (1)") for e in w.events("CLEAN_LINE_DEFERRED"))
    assert any(e.detail.startswith("edge 0: obstacle at") for e in w.events("CLEAN_OBSTACLE"))
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert _retreats(w) and job.leg.kind == EDGE_BACK
    assert not w.events("CLEAN_STUCK")


# ---- 진행 없음: 세지 않고 알린 뒤 다리를 보내지 않는다 ----
def test_on_no_progress_is_not_counted_and_the_cleaner_stands_still():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.2)
    w.finish(line.goal_id, False, "NO_PROGRESS")
    [note] = w.events("CLEAN_NO_PROGRESS")
    assert note.level == "ERROR"
    assert note.detail.startswith(f"line {k}: ") and "stands still until the operator moves it" \
        in note.detail
    assert not w.events("CLEAN_LINE_DONE") and not w.events("CLEAN_LINE_DEFERRED")
    sent = len(w.moves()) + len(_retreats(w))
    w.state[CLEANER_NAME] = "IDLE"
    for _ in range(300):
        w.step()
    assert len(w.moves()) + len(_retreats(w)) == sent
    assert len(w.events("CLEAN_NO_PROGRESS")) == 1


def test_on_no_progress_on_the_edge_does_not_back_off():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    _walk(w, cmd.path, _mid_edge(w.t._clean_plan.edges[0]))
    w.finish(cmd.goal_id, False, "NO_PROGRESS")
    w.state[CLEANER_NAME] = "IDLE"
    for _ in range(100):
        w.step()
    assert not _retreats(w) and w.events("CLEAN_NO_PROGRESS")
    assert 0 not in job.edge_done


def test_on_reinstate_after_no_progress_starts_again():
    w = _world()
    k, a, b, line = w.to_line()
    w.finish(line.goal_id, False, "NO_PROGRESS")
    held = list(w.t.grants.held_by(CLEANER_NAME))
    assert w.t.confirm_clear(CLEANER_NAME, held, "moved by hand") is not None
    assert w.t.reinstate(CLEANER_NAME)
    assert not w.job.no_progress


# ---- 끔(기본): 지금과 같다 ----
def test_off_no_progress_is_an_ordinary_failure():
    w = World()
    k, a, b, line = w.to_line()
    w.finish(line.goal_id, False, "NO_PROGRESS")
    assert any(e.detail.startswith(f"line {k} (1): NO_PROGRESS")
               for e in w.events("CLEAN_LINE_DEFERRED"))
    assert not w.events("CLEAN_NO_PROGRESS")


def test_off_a_blocked_line_still_detours_after_two_seconds():
    w = World()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.25), "unknown"))
    assert _cancels(w, line.goal_id) and w.events("CLEAN_DETOUR")
    assert not w.events("CLEAN_OBSTACLE")
