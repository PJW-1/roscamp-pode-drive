"""청소 로봇 정적 장애물 v2: 남은 부분 건너뛰기와 바퀴 끝 한 번 다시 시도(TT-75 v2).

설계 docs/design_cleaner_static_v2_2026-12-05.md 2절.
clean_static_obstacle과 clean_obstacle_skip_rest를 함께 켜면: 줄 다리가 장애물 앞에서
clean_obstacle_wait_s를 넘게 서 있으면 그 줄 전체를 미루지 않는다. 지금까지 덮은 앞부분은
덮은 것으로 세고, 진행점부터 줄 끝까지를 못 덮은 칸으로 남긴 뒤 다음 줄로 간다(CLEAN_OBSTACLE).
그 바퀴의 줄이 모두 끝나면 남은 부분마다 한 번씩 다시 간다. 다시 막히면 그 바퀴에서 포기하고
다음 바퀴로 넘기지 않는다. 가장자리 다리는 미룬 뒤 물러나는 흐름 그대로, 다시 시도는 한 번만이다.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
from fleet_core.common.commands import CancelCmd
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import BACK, EDGE, EDGE_BACK
from test_zone_clean_edge import _lines_done, _mid_edge, _retreats, _walk
from test_zone_cleaning import CLEANER_NAME, World, _blocked

WAIT_S = 5.0


def _on(**extra):
    return replace(load_params(), clean_static_obstacle=True, clean_obstacle_skip_rest=True,
                   clean_obstacle_wait_s=WAIT_S, **extra)


def _world(starts=None, **extra):
    return World(starts, params=_on(**extra))


def _cancels(w, goal_id):
    return [o for o in w.out if isinstance(o, CancelCmd) and o.goal_id == goal_id]


def _obstacle_notes(w, start):
    return [e for e in w.events("CLEAN_OBSTACLE") if e.detail.startswith(start)]


def _cells(w, pts):
    return w.t._clean_plan.cells([pts])


def _left(w, segs):
    """segs의 청소 폭 칸 합집합에서 이 바퀴에 덮은 칸(끝낸 줄과 덮은 앞부분)을 뺀 바닥 칸 수."""
    plan, job = w.t._clean_plan, w.job
    grid = plan.grid
    left = plan.cov.covered_by(grid, plan.params, [list(s) for s in segs])
    have = plan.cov.covered_by(grid, plan.params, [list(job.segs[k]) for k in job.done]
                               + [list(p) for p in job.parts])
    return int((left & ~have & grid.floor).sum())


def _skip_line(w, s_here=0.25, s_seen=0.33):
    """첫 줄을 s_here까지 가다 s_seen의 장애물 앞에서 WAIT_S 넘게 선다."""
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, s_here)
    seen = w.at(a, b, s_seen)
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    return k, a, b, line, seen


def _finish_current(w):
    """지금 다리 끝에 서서 성공으로 끝낸다."""
    cur = w.moves()[-1]
    w.state[CLEANER_NAME] = "IDLE"
    w.pos[CLEANER_NAME] = cur.path[-1][:2]
    w.report()
    w.finish(cur.goal_id)
    return cur


def _lap_note(w, where):
    """바퀴 끝 요약(CLEAN_LAP_DONE)을 바로 내게 해 그 글을 돌려준다."""
    w.t._clean_lap_report(w.t._robots[CLEANER_NAME], w.job, where)
    w.out += w.t.take_output()
    return w.events("CLEAN_LAP_DONE")[-1].detail


def _to_retry(w):
    """지금 다리를 끝내고 남은 줄을 모두 쓴 것으로 두어 다음 tick에 다시 시도를 보내게 한다."""
    job = w.job
    _finish_current(w)
    job.queue, job.waiting = [], []
    for _ in range(20):
        w.step()
        if job.leg is not None and job.leg.line in job.retry:
            return job.leg.line, w.moves()[-1]
    raise AssertionError("no retry leg was sent")


# ---- 기본값과 설정 ----
def test_skip_rest_is_off_by_default_and_needs_the_static_obstacle_flag():
    p = load_params()
    assert p.clean_obstacle_skip_rest is False
    with pytest.raises(ValueError, match="clean_obstacle_skip_rest"):
        replace(p, clean_obstacle_skip_rest=True)


# ---- 남은 부분 건너뛰기: 앞부분은 덮은 것으로, 진행점부터 끝까지는 못 덮은 칸으로 ----
def test_a_blocked_line_skips_only_the_rest_and_goes_on():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    assert _cancels(w, line.goal_id)
    assert not w.events("CLEAN_DETOUR") and not w.moves("nav_goal")
    # 줄 전체를 미루지 않는다
    assert not w.events("CLEAN_LINE_DEFERRED") and not w.events("CLEAN_LINE_SKIPPED")
    assert k not in job.queue and k not in job.waiting and k not in job.skipped
    assert k not in job.done
    cut = w.at(a, b, 0.25)
    [rest] = job.rests
    assert rest.what == f"line {k}"
    assert math.dist(rest.seg[0], cut) < 1e-6 and math.dist(rest.seg[-1], b) < 1e-6
    assert rest.cells == _cells(w, [cut, b]) > 0
    # 앞부분(줄 시작점 ~ 진행점)은 덮은 것으로 센다
    [part] = job.parts
    assert math.dist(part[0], a) < 1e-6 and math.dist(part[1], cut) < 1e-6
    # 장애물 점은 12-03처럼 바퀴 동안 기억한다
    assert job.obstacles == [seen]
    # 알림: 줄 번호, 장애물 점, 기다린 초, 건너뛴 구간, 못 덮은 칸 수
    [note] = w.events("CLEAN_OBSTACLE")
    assert note.level == "WARN"
    span = math.dist(a, b)
    assert note.detail == (
        f"line {k}: obstacle at ({seen[0]:.2f}, {seen[1]:.2f}) for 5 s, skips the rest "
        f"(0.25-{span:.2f} m of the line, ({cut[0]:.3f}, {cut[1]:.3f})-({b[0]:.3f}, {b[1]:.3f})), "
        f"{rest.cells} cells left, retries once at the end of the lap")
    # 다음 줄로 넘어간다
    assert job.leg is not None and job.leg.line != k


def test_the_front_part_counts_in_the_lap_cover():
    w = _world()
    _skip_line(w)
    job = w.job
    plan = w.t._clean_plan
    job.done = []
    note = _lap_note(w, "here")
    assert f"covered {plan.covered(job.parts):.3f} of the clean grid" in note
    assert plan.covered(job.parts) > 0
    assert note.endswith("here, obstacles left 0 cells uncovered")


def test_blocked_before_reaching_the_line_leaves_the_whole_line():
    w = _world()
    k, a, b, line = w.to_line()
    # 줄 시작점 옆(줄 위가 아님)에서 막혔다
    span = math.dist(a, b)
    nx, ny = -(b[1] - a[1]) / span, (b[0] - a[0]) / span
    w.pos[CLEANER_NAME] = (a[0] + 0.1 * nx, a[1] + 0.1 * ny)
    _blocked(w, WAIT_S + 0.3, obstacle=(*a, "unknown"))
    job = w.job
    assert job.parts == []
    [rest] = job.rests
    assert math.dist(rest.seg[0], a) < 1e-6 and math.dist(rest.seg[-1], b) < 1e-6


def test_without_a_reported_point_the_rest_is_still_skipped_and_nothing_remembered():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.25)
    _blocked(w, WAIT_S + 0.3)
    job = w.job
    assert job.obstacles == [] and len(job.rests) == 1
    [note] = w.events("CLEAN_OBSTACLE")
    assert note.detail.startswith(f"line {k}: obstacle ahead, no point reported, for 5 s, "
                                  "skips the rest")


def test_the_robot_driving_on_within_the_wait_skips_nothing():
    w = _world()
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    _blocked(w, WAIT_S - 1.0, obstacle=(*w.at(a, b, 0.2), "unknown"))
    w.state[CLEANER_NAME] = "MOVING"
    for i in range(60):
        w.pos[CLEANER_NAME] = w.at(a, b, 0.1 + 0.002 * i)
        w.step()
    assert not _cancels(w, line.goal_id) and not w.events("CLEAN_OBSTACLE")
    assert w.job.rests == []


# ---- 바퀴 끝 다시 시도: 한 번만 ----
def test_the_rest_is_tried_once_at_the_end_of_the_lap_and_can_finish():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    rest = job.rests[0]
    n, cmd = _to_retry(w)
    assert n >= len(w.t._clean_plan.lines) and job.retry[n] == rest
    # 다시 시도 전에 점 기억을 지운다(실제로 가서 다시 본다)
    assert job.obstacles == [] and job.rests == []
    [note] = w.events("CLEAN_OBSTACLE_RETRY")
    assert note.detail == f"lap 1: retries 1 parts left by obstacles once: line {k} as line {n}"
    assert math.dist(cmd.path[-1][:2], b) < 1e-6
    assert any(math.dist(p[:2], rest.seg[0]) < 1e-6 for p in cmd.path)
    # 치워졌다: 끝까지 가면 그 줄을 끝낸다. 남은 칸 없이 집으로
    w.pos[CLEANER_NAME] = b
    w.report()
    w.finish(cmd.goal_id)
    assert any(e.detail.startswith(f"line {n} ") for e in w.events("CLEAN_LINE_DONE"))
    w.step()
    assert job.stage == BACK and job.lost == []
    assert not w.events("CLEAN_LAP_START")[1:]


def test_a_retry_blocked_again_gives_up_this_lap_and_is_not_carried_to_the_next():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    n, cmd = _to_retry(w)
    c0, c1 = job.segs[n]
    w.pos[CLEANER_NAME] = c0
    w.state[CLEANER_NAME] = "MOVING"
    w.step()
    span = math.dist(c0, c1)
    here = (c0[0] + (c1[0] - c0[0]) * 0.03 / span, c0[1] + (c1[1] - c0[1]) * 0.03 / span)
    w.pos[CLEANER_NAME] = here
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    assert _cancels(w, cmd.goal_id)
    [lost] = job.lost
    assert lost.what == f"line {n} (retry of line {k})"
    assert lost.cells == _cells(w, [here, c1])
    [note] = _obstacle_notes(w, f"line {n} (retry of line {k}):")
    assert "retry failed" in note.detail
    assert note.detail.endswith(f"{lost.cells} cells left uncovered this lap")
    assert job.rests == [] and n not in job.queue and n not in job.waiting
    # 다시 시도하지 않고 집으로 간다. 바퀴 끝 요약에 남은 칸을 적는다
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.stage == BACK
    assert len(w.events("CLEAN_OBSTACLE_RETRY")) == 1
    assert _lap_note(w, "home").endswith(
        f"home, obstacles left {_left(w, [lost.seg])} cells uncovered: line {n} "
        f"(retry of line {k})")


def test_a_retry_line_given_up_after_deferrals_is_not_carried_to_the_next_lap():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    n, cmd = _to_retry(w)
    # 다시 시도 줄이 다른 까닭(운반 로봇 겹침 등)으로 한도를 넘게 미뤄졌다
    m = w.t._robots[CLEANER_NAME]
    w.t._clean_cancel(m, job)
    job.leg = None
    for _ in range(w.params.clean_defer_limit + 1):
        w.t._clean_defer(m, job, n, "test")
        if n in job.waiting:
            job.waiting.remove(n)
    assert n in job.skipped
    assert [r.what for r in job.lost] == [f"line {k}"]
    job.queue, job.waiting = [], []
    w.now = max(w.now, job.retry_at) + 0.01
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    # 포기한 다시 시도 줄만 남았으면 다음 바퀴로 잇지 않고 집으로 간다
    assert job.stage == BACK and len(w.events("CLEAN_LAP_START")) == 1


# ---- 동료 로봇: 보고 점 둘레에 운반 로봇이 있으면 정적 장애물로 세지 않는다 ----
def test_a_transport_in_the_way_keeps_the_two_second_deferral():
    w = World({"pode1": "P-2", CLEANER_NAME: "P-1"}, params=_on())
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.1)
    w.pos["pode1"] = w.at(a, b, 0.3)
    w.state["pode1"] = "MOVING"
    _blocked(w, 2.3, obstacle=(*w.at(a, b, 0.2), "unknown"))
    assert any(f"line {k} (1): blocked for 2 s by pode1" in e.detail
               for e in w.events("CLEAN_LINE_DEFERRED"))
    assert not w.events("CLEAN_OBSTACLE")
    assert w.job.rests == [] and w.job.obstacles == []


# ---- 가장자리 다리: 미루고 물러난 뒤, 다시 시도는 한 번만 ----
def _edge_blocked(w, job, cmd):
    pts = w.t._clean_plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    assert job.leg.kind == EDGE and job.leg.line == 0
    here = w.pos[CLEANER_NAME]
    seen = (here[0] - 0.1, here[1])
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    return here, seen


def test_an_edge_is_deferred_backs_off_and_given_up_on_the_second_block():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    job.edge_queue = []  # 다리 0만 남긴다
    cmd = w.moves()[-1]
    here, seen = _edge_blocked(w, job, cmd)
    assert _cancels(w, cmd.goal_id)
    assert any(e.detail.startswith("edge 0 (1)") for e in w.events("CLEAN_LINE_DEFERRED"))
    pts = w.t._clean_plan.edges[0]
    i = 1  # _mid_edge는 pts[1]~pts[2] 가운데
    cells = _cells(w, [here, *pts[i + 1:]])
    [note] = _obstacle_notes(w, "edge 0:")
    assert note.detail == (f"edge 0: obstacle at ({seen[0]:.2f}, {seen[1]:.2f}) for 5 s, "
                           f"{cells} cells left from ({here[0]:.3f}, {here[1]:.3f}), "
                           "retries once when the edge legs are done")
    assert job.edge_waiting == [0] and 0 in job.edge_retry
    # 지나온 선을 따라 물러난다
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert _retreats(w) and job.leg.kind == EDGE_BACK
    back = _retreats(w)[-1]
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.finish(back.goal_id)
    # 큐가 비면 한 번 다시 간다
    w.now = max(w.now, job.retry_at) + 0.01
    for _ in range(20):
        w.step()
        if job.leg is not None and job.leg.kind == EDGE:
            break
    assert job.leg.kind == EDGE and job.leg.line == 0 and job.obstacles == []
    again = w.moves()[-1]
    here2, _ = _edge_blocked(w, job, again)
    assert _cancels(w, again.goal_id)
    [failed] = [e for e in _obstacle_notes(w, "edge 0:") if "retry failed" in e.detail]
    assert failed.detail.endswith(f"retry failed, gives up this lap, {cells} cells left "
                                  "uncovered this lap")
    assert job.edge_skipped == [0] and [r.what for r in job.lost] == ["edge 0"]
    assert len(w.events("CLEAN_LINE_DEFERRED")) == 1


# ---- 끔: clean_static_obstacle만 켜면 12-03처럼 줄 전체를 미룬다 ----
def test_static_obstacle_alone_still_defers_the_whole_line():
    w = World(params=replace(load_params(), clean_static_obstacle=True))
    k, a, b, line = w.to_line()
    w.pos[CLEANER_NAME] = w.at(a, b, 0.25)
    _blocked(w, 10.3, obstacle=(*w.at(a, b, 0.33), "unknown"))
    assert any(e.detail.startswith(f"line {k} (1)") for e in w.events("CLEAN_LINE_DEFERRED"))
    assert w.job.rests == [] and w.job.parts == []
    assert "obstacles left" not in _lap_note(w, "here")


# ---- 진행점은 이 다리에서 줄 시작점에 닿은 뒤에만 센다(축 위를 지나 다가가다 막힌 경우) ----
def _line_sent_far(w):
    """나가기를 끝내고 첫 줄 다리를 받되 줄 시작점에는 서지 않는다."""
    w.step()
    out = w.moves()[-1]
    w.pos[CLEANER_NAME] = (out.x, out.y)
    w.finish(out.goal_id)
    job = w.job
    # 줄 시작점이 지금 자리에서 먼 줄을 먼저 보낸다
    k = max(job.queue, key=lambda i: math.dist((out.x, out.y), job.segs[i][0]))
    job.queue = [k] + [i for i in job.queue if i != k]
    w.step()
    assert job.leg.line == k
    a, b = job.segs[k]
    assert math.dist((out.x, out.y), a) > w.params.arrival_tolerance_m
    return k, a, b, w.moves()[-1]


def test_on_the_axis_without_reaching_the_start_leaves_the_whole_line():
    w = _world()
    k, a, b, line = _line_sent_far(w)
    span = math.dist(a, b)
    # 줄 끝 쪽에서 줄 축을 따라 시작점으로 가다 상자 앞에 섰다(시작점에는 닿지 않음)
    w.pos[CLEANER_NAME] = w.at(a, b, span / 2)
    _blocked(w, WAIT_S + 0.3, obstacle=(*w.at(a, b, span / 2 - 0.08), "unknown"))
    job = w.job
    assert job.parts == [] and k not in job.done
    [rest] = job.rests
    assert math.dist(rest.seg[0], a) < 1e-6 and math.dist(rest.seg[-1], b) < 1e-6


def test_near_the_end_without_reaching_the_start_is_not_counted_done():
    w = _world()
    k, a, b, line = _line_sent_far(w)
    w.pos[CLEANER_NAME] = w.at(a, b, math.dist(a, b) - 0.01)
    _blocked(w, WAIT_S + 0.3, obstacle=(*w.at(a, b, 0.0), "unknown"))
    job = w.job
    assert k not in job.done and not w.events("CLEAN_LINE_DONE")
    [rest] = job.rests
    assert math.dist(rest.seg[0], a) < 1e-6
    assert _obstacle_notes(w, f"line {k}:")


def test_a_retry_approached_along_its_axis_from_the_far_end_is_lost_whole():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    n, cmd = _to_retry(w)
    c0, c1 = job.segs[n]
    parts = list(job.parts)
    # 다시 시도 줄 (cut, b)에 b 쪽에서 다가가다 상자 앞에서 섰다
    mid = ((c0[0] + c1[0]) / 2, (c0[1] + c1[1]) / 2)
    w.pos[CLEANER_NAME] = mid
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    [lost] = job.lost
    assert math.dist(lost.seg[0], c0) < 1e-6 and math.dist(lost.seg[-1], c1) < 1e-6
    assert job.parts == parts


# ---- 비키기 등으로 다시 넣은 줄: 지나온 앞부분은 덮은 것으로 남긴다 ----
def _requeue_at(w, s):
    k, a, b, line = w.to_line()
    job = w.job
    m = w.t._robots[CLEANER_NAME]
    w.pos[CLEANER_NAME] = w.at(a, b, s)
    w.step()
    w.t._clean_cancel(m, job)
    w.t._clean_requeue(m, job)
    return k, a, b, job


def test_a_requeued_line_keeps_its_front_part_in_the_lap_cover():
    w = _world()
    k, a, b, job = _requeue_at(w, 0.2)
    cut = w.at(a, b, 0.2)
    assert math.dist(job.segs[k][0], cut) < 1e-6 and job.queue[0] == k
    [part] = job.parts
    assert math.dist(part[0], a) < 1e-6 and math.dist(part[1], cut) < 1e-6


def test_static_obstacle_alone_requeue_keeps_no_parts():
    w = World(params=replace(load_params(), clean_static_obstacle=True))
    k, a, b, job = _requeue_at(w, 0.2)
    assert job.parts == []


def test_a_requeue_near_the_end_before_reaching_the_start_does_not_finish_the_line():
    w = _world()
    k, a, b, line = _line_sent_far(w)
    job = w.job
    m = w.t._robots[CLEANER_NAME]
    # 시작점에 간 적 없이 줄 끝 가까이 축 위에서 다리가 거둬졌다
    w.pos[CLEANER_NAME] = w.at(a, b, math.dist(a, b) - 0.01)
    w.step()
    w.t._clean_cancel(m, job)
    w.t._clean_requeue(m, job)
    assert k not in job.done and job.queue[0] == k
    assert job.segs[k] == (a, b) and job.parts == []


def test_reaching_the_start_after_the_leg_was_cancelled_does_not_count():
    w = _world()
    k, a, b, line = _line_sent_far(w)
    job = w.job
    m = w.t._robots[CLEANER_NAME]
    # 다리가 바깥에서 거둬진(STOP) 뒤 재개 전에 로봇이 시작점에 들어왔다
    w.t._clean_cancel(m, job)
    assert job.leg is not None and job.goal_id is None
    w.pos[CLEANER_NAME] = a
    w.report()
    assert not job.line_reached
    w.pos[CLEANER_NAME] = w.at(a, b, 0.2)
    w.report()
    w.t._clean_requeue(m, job)
    assert job.parts == [] and job.segs[k] == (a, b)


# ---- 장애물로 미룬 가장자리 다리가 다른 까닭으로 포기되어도 못 덮은 칸으로 남긴다 ----
def test_an_edge_deferred_by_an_obstacle_then_given_up_for_another_reason_is_lost():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    job.edge_queue = []
    here, seen = _edge_blocked(w, job, w.moves()[-1])
    m = w.t._robots[CLEANER_NAME]
    pts = w.t._clean_plan.edges[0]
    cells = _cells(w, [here, *pts[2:]])
    assert job.lost == []
    # 그 뒤 길 없음 · 동료 로봇으로 한도를 넘게 미뤄졌다
    for _ in range(w.params.clean_defer_limit):
        if 0 in job.edge_waiting:
            job.edge_waiting.remove(0)
        w.t._edge_defer(m, job, 0, "no way")
    assert 0 in job.edge_skipped
    [lost] = job.lost
    assert lost.what == "edge 0" and lost.cells == cells
    # 한 번만 넣는다
    w.t._edge_defer(m, job, 0, "no way")
    assert len(job.lost) == 1


def test_an_edge_already_at_the_deferral_limit_is_lost_once():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    job.edge_queue = []
    job.edge_deferrals[0] = w.params.clean_defer_limit
    _edge_blocked(w, job, w.moves()[-1])
    assert 0 in job.edge_skipped
    assert [r.what for r in job.lost] == ["edge 0"]


# ---- 바퀴 끝 남은 칸: 남긴 부분들의 칸 합집합에서 그 바퀴에 덮은 칸을 뺀다 ----
def test_the_lap_note_counts_left_cells_once_and_not_the_covered_ones():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    rest = job.rests[0]
    job.lost = [rest, rest]
    job.done = []
    expect = _left(w, [rest.seg])
    assert 0 < expect < rest.cells
    assert f"obstacles left {expect} cells uncovered" in _lap_note(w, "here")


# ---- 다시 시도 줄도 동료 로봇 · 길 없음 미룸은 기존 한도대로 다시 보낸다 ----
def test_a_retry_line_failing_for_other_reasons_is_sent_up_to_the_deferral_limit():
    w = _world()
    k, a, b, line, seen = _skip_line(w)
    job = w.job
    n, cmd = _to_retry(w)
    sent = {cmd.goal_id}
    for _ in range(400):
        if job.leg is not None and job.leg.line == n and job.goal_id is not None:
            sent.add(job.goal_id)
            w.finish(job.goal_id, success=False, reason="ABORTED")
        w.now = max(w.now, job.retry_at)
        w.state[CLEANER_NAME] = "IDLE"
        w.step()
        if n in job.skipped:
            break
    limit = w.params.clean_defer_limit
    retry_moves = [c for c in w.moves() if c.goal_id in sent]
    assert len(sent) == len(retry_moves) == limit + 1
    deferred = [e for e in w.events("CLEAN_LINE_DEFERRED") if e.detail.startswith(f"line {n} ")]
    assert len(deferred) == limit
    assert n in job.skipped and [r.what for r in job.lost] == [f"line {k}"]
    assert len(w.events("CLEAN_OBSTACLE_RETRY")) == 1
