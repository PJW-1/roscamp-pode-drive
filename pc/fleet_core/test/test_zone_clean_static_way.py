"""청소 로봇 정적 장애물: 다음 줄 · 다음 가장자리로 가는 이동 길의 몸 틈 검사(TT-75, 12-07 G9 재판).

12-07 새벽 판(results/2026-12-06/cleaner_static_v3_gz/README.md 4절):
- V3: 바퀴 끝 다시 시도 줄 14로 가다 상자 동쪽 면에 닿음(다시 시도에서 점 기억을 지움).
- V7: edge 1 포기 뒤 보낸 edge 2로 가다 상자 모서리에 닿음.
이동 길(지금 자리 → 줄 · 가장자리 시작점)은 바퀴 동안 본 점(boxes)을 지우지 않고 본다. 몸 틈 안을 지나면
그 밖으로 둘러 가고, 둘러 갈 수 없으면 보내지 않는다(줄은 남긴 부분, 가장자리는 미룸 · 다시 시도면 포기).
clean_static_obstacle · clean_obstacle_skip_rest · clean_obstacle_body_check를 모두 켰을 때만 본다.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import EDGE, LINE, OBSTACLE_SIDE_M, _path_gap
from test_zone_clean_edge import _lines_done
from test_zone_clean_static_v3 import _notes, _past_retry, _sent, _v3_line2_blocked, _world
from test_zone_cleaning import CLEANER_NAME, World, _blocked


def _safe(w):
    return w.t._clean_plan.cov.body_half_width() + OBSTACLE_SIDE_M


def _way_gap(w, leg, q):
    """보낸 다리의 이동 길(줄 · 가장자리 시작점까지)을 둥글게 본 길과 점 q의 거리."""
    plan = w.t._clean_plan
    pts = list(leg.points)
    way = pts[:-1] if leg.kind != EDGE else pts[:len(pts) - len(plan.edges[leg.line]) + 1]
    return _path_gap(q, plan.cov.rounded(way, plan.radius))


def test_the_retry_keeps_the_seen_points_for_the_way():
    w = _world()
    job = _v3_line2_blocked(w)
    assert job.boxes == [(0.42, 0.52)]
    _past_retry(w, job)
    # 몸 틈 기억(bodies)은 V2 때문에 지우지만, 이동 길에 쓰는 기억(boxes)은 바퀴 끝까지 둔다
    assert job.bodies == [] and job.boxes == [(0.42, 0.52)]


def test_a_retry_line_goes_around_the_seen_point_on_its_way():
    w = _world()
    job = _v3_line2_blocked(w)
    _past_retry(w, job)
    # 다시 시도 줄 14(줄 2)를 보낸다. 시작점으로 가는 길은 기억한 점의 몸 틈 밖으로 둘러 간다
    assert job.leg is not None and job.leg.line == 14 and _sent(w, "line 14 ")
    # 막힌 자리(0.49, 0.53)가 이미 틈 안(0.071 m)이라 지금보다 다가가지 않는 길이다(옛 길은 1.5 mm까지 다가감)
    here, q = job.leg.points[0], (0.42, 0.52)
    assert math.dist(here, q) < _safe(w)
    assert _way_gap(w, job.leg, q) >= math.dist(here, q) - w.t._clean_plan.grid.res / 2


def test_a_retry_line_whose_start_is_inside_the_body_gap_is_lost_not_sent():
    w = _world()
    job = _v3_line2_blocked(w)
    a2 = w.t._clean_plan.lines[2][0]
    # v3_1 줄 14 시작(0.469, 0.413)과 점(0.42, 0.46) 사이 0.068 m처럼 시작점이 몸 틈 안
    q = (a2[0] + 0.04, a2[1] + 0.04)
    job.boxes.append(q)
    _past_retry(w, job)
    assert not _sent(w, "line 14 ")
    [note] = [e for e in _notes(w, "line 14 (retry of line 2):") if "body gap" in e.detail]
    assert note.level == "WARN"
    assert note.detail.startswith("line 14 (retry of line 2): known obstacle at (")
    assert "within the body gap (0.076 m) of the way to its start, retry failed" in note.detail
    assert "line 14 (retry of line 2)" in [r.what for r in job.lost]


def test_a_first_line_whose_way_cannot_leave_the_body_gap_is_left_for_the_lap_end():
    w = _world()
    k, a, b, line = w.to_line(3)
    job = w.job
    a5 = w.t._clean_plan.lines[5][0]
    job.queue = [5]
    job.done = [i for i in range(len(job.segs)) if i != 5]
    job.boxes = [(a5[0] + 0.03, a5[1])]
    w.pos[CLEANER_NAME] = b
    w.report()
    w.finish(line.goal_id)
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert not _sent(w, "line 5 ")
    [note] = [e for e in _notes(w, "line 5:") if "of the way to its start" in e.detail]
    assert note.level == "WARN"
    assert note.detail.endswith("retries once at the end of the lap")
    # 남은 줄이 없으니 같은 tick에 바퀴 끝 다시 시도로 넣는다(점 기억은 그대로라 다시 보내지 않는다)
    [retry] = w.events("CLEAN_OBSTACLE_RETRY")
    assert "line 5 as line 14" in retry.detail and not _sent(w, "line 14 ")


def test_an_edge_whose_way_ends_inside_the_body_gap_is_deferred_not_sent():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    pts = w.t._clean_plan.edges[0]
    job.boxes = [(pts[0][0] + 0.03, pts[0][1])]
    job.edge_queue = [0]  # 다른 다리는 끝낸 것으로 둔다
    w.step()
    assert not _sent(w, "edge 0 ")
    [note] = [e for e in _notes(w, "edge 0:") if "of the way to its start" in e.detail]
    assert note.level == "WARN" and note.detail.endswith("deferred (1)")
    assert 0 in job.edge_waiting
    # 한 번만 다시 본다(Codex 12-07): 다시 볼 때도 틈 안이면 이 바퀴에서 포기하고 못 덮은 칸으로 남긴다
    assert 0 in job.edge_retry
    w.now = max(w.now, job.retry_at) + 0.01
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert not _sent(w, "edge 0 ")
    assert [e for e in _notes(w, "edge 0:") if "retry failed, gives up this lap" in e.detail]
    assert 0 in job.edge_skipped and "edge 0" in [r.what for r in job.lost]


def test_a_retried_edge_whose_way_ends_inside_the_body_gap_is_given_up():
    # V7: edge 2는 한 번 막혀 다시 시도를 기다린다(edge_retry). 그 길이 몸 틈 안이면 보내지 않고 이 바퀴에서 포기
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    pts = w.t._clean_plan.edges[0]
    job.boxes = [(pts[0][0] + 0.03, pts[0][1])]
    job.edge_retry.add(0)
    w.step()
    assert not _sent(w, "edge 0 ")
    [note] = [e for e in _notes(w, "edge 0:") if "of the way to its start" in e.detail]
    assert note.level == "WARN" and "retry failed, gives up this lap" in note.detail
    assert note.detail.endswith("cells left uncovered this lap")
    assert 0 in job.edge_skipped and "edge 0" in [r.what for r in job.lost]
    # 같은 tick에 다음 다리로 간다(edge 1도 같은 재연결 점 둘레라 미루고 edge 2)
    assert _sent(w, "edge 2 ")


def test_standing_inside_the_body_gap_a_way_that_moves_away_is_still_sent():
    # 이동 길 검사는 이미 틈 안에 섰으면 지금보다 다가가는 길만 막는다(갇혀 모든 다리를 막지 않게)
    w = _world()
    w.to_line(3)
    m = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[3]
    here = (a[0] + 0.30, a[1] - 0.20)
    m.x, m.y = here
    w.job.boxes = [(here[0] + 0.05, here[1])]
    leg = w.t._leg(LINE, "clean_line_3", [here, a, b], None, 3)
    out, why = w.t._way_refusal(m, w.job, leg, lambda: None)
    assert why == "" and out is leg


def _crossing_leg(w):
    """줄 3 시작점으로 곧게 가는 길 한가운데에 본 점이 있는 다리."""
    w.to_line(3)
    m = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[3]
    here = (a[0] + 0.40, a[1] - 0.30)
    m.x, m.y = here
    w.job.boxes = [((here[0] + a[0]) / 2, (here[1] + a[1]) / 2)]
    return m, w.t._leg(LINE, "clean_line_3", [here, a, b], None, 3)


def test_a_way_through_a_seen_point_is_refused_without_a_way_around():
    w = _world()
    m, leg = _crossing_leg(w)
    out, why = w.t._way_refusal(m, w.job, leg, lambda: None)
    assert why.endswith("of the way to its start") and out is leg


@pytest.mark.parametrize("off", [dict(clean_obstacle_body_check=False),
                                 dict(clean_static_obstacle=False, clean_obstacle_skip_rest=False)])
def test_with_a_flag_off_the_way_is_not_checked(off):
    w = World(params=replace(load_params(), **{**dict(clean_static_obstacle=True,
                                                      clean_obstacle_skip_rest=True), **off}))
    m, leg = _crossing_leg(w)
    out, why = w.t._way_refusal(m, w.job, leg, lambda: None)
    assert why == "" and out is leg


def test_the_default_static_obstacle_off_keeps_no_points():
    w = World()
    w.to_line(2)
    _blocked(w, 20.0, obstacle=(0.42, 0.52, "unknown"))
    assert w.job.boxes == [] and w.job.obstacles == []


def test_a_new_lap_forgets_the_seen_points():
    w = _world()
    w.to_line(3)
    w.job.boxes = [(0.42, 0.52)]
    w.t._clean_carry_lap(w.t._robots[CLEANER_NAME], w.job, w.now)
    assert w.job.boxes == []


def test_the_corner_into_the_line_is_checked_as_rounded():
    # Codex 12-07: 보낸 길은 시작점 모서리를 첫 구간과 함께 둥글게 돈다(반지름 0.1 m). 꺾은선은 틈 밖이어도
    # 모서리 곡선 안쪽의 점은 틈 안이다
    w = _world()
    w.to_line(3)
    m = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[3]
    ux = 1.0 if b[0] > a[0] else -1.0
    here = (a[0], a[1] - 0.4)
    m.x, m.y = here
    q = (a[0] + ux * 0.08, a[1] - 0.08)
    assert _path_gap(q, [here, a]) >= _safe(w) and _path_gap(q, [a, b]) >= _safe(w)
    w.job.boxes = [q]
    leg = w.t._leg(LINE, "clean_line_3", [here, a, b], None, 3)
    out, why = w.t._way_refusal(m, w.job, leg, lambda: None)
    assert why.endswith("of the way to its start")


def test_a_point_beside_the_line_start_still_refuses_the_corner():
    # 12-07 오후 v3_1: 줄 첫 구간 몸 틈 안의 점이라고 모서리 곡선을 빼 주면 그 곡선으로 상자 옆을 깎아 닿았다
    w = _world()
    w.to_line(3)
    m = w.t._robots[CLEANER_NAME]
    a, b = w.job.segs[3]
    ux = 1.0 if b[0] > a[0] else -1.0
    here = (a[0], a[1] - 0.4)
    m.x, m.y = here
    # v3_1 줄 14: 시작 (0.505, 0.413)에서 아래로 꺾여 서쪽으로, 점 (0.41, 0.46)은 줄에서 0.0475 m, 곡선에서 0.047 m
    w.job.boxes = [(a[0] + ux * 0.095, a[1] - 0.0475)]
    assert _path_gap(w.job.boxes[0], [here, a]) >= _safe(w)
    leg = w.t._leg(LINE, "clean_line_3", [here, a, b], None, 3)
    out, why = w.t._way_refusal(m, w.job, leg, lambda: None)
    assert why.endswith("of the way to its start")
