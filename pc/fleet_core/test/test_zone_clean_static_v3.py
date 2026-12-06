"""청소 로봇 정적 장애물 v3: 12-05 Gazebo 재판(G6) V7 · V3 불합격을 고친 결함 고침 둘(TT-75).

1. V7: 가장자리에서 물러나기(후진)가 clean_edge_back_limit번 거절 · 실패하면 그 다리를 이 바퀴에서
   포기하고(남은 부분은 못 덮은 칸) CLEAN_EDGE_BACK_GIVEN_UP을 낸 뒤 다음 다리로 간다. 0이면 옛 동작(끝없이).
2. V3: 미룬 줄을 다시 보낼 때 그 줄이나 줄 시작점으로 가는 길이 이 바퀴에 본 장애물 점의 몸 틈
   (몸 반폭 + OBSTACLE_SIDE_M) 안을 지나면 보내지 않는다(clean_obstacle_body_check). 남은 부분처럼
   못 덮은 칸으로 두고 CLEAN_OBSTACLE로 알린다.
결과 results/2026-12-05/cleaner_static_v2_gz_rerun/README.md 3.2절.
"""
from __future__ import annotations

import math
from dataclasses import replace

import pytest
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.cleaning import EDGE, EDGE_BACK
from test_zone_clean_edge import _lines_done, _mid_edge, _retreats, _walk
from test_zone_cleaning import CLEANER_NAME, World, _blocked

WAIT_S = 5.0
# V3 장면: 넓은 곳 줄 상자(scenes.py "wide")
BOX, BOX_HALF = (0.375, 0.488), 0.04


def _on(**extra):
    return replace(load_params(), clean_static_obstacle=True, clean_obstacle_skip_rest=True,
                   clean_obstacle_wait_s=WAIT_S, **extra)


def _world(**extra):
    return World(params=_on(**extra))


def _sent(w, start):
    return [e for e in w.events("CLEAN_SENT") if e.detail.startswith(start)]


def _notes(w, start):
    return [e for e in w.events("CLEAN_OBSTACLE") if e.detail.startswith(start)]


def _past_retry(w, job, limit=200):
    """미룬 줄을 다시 보는 때까지 IDLE로 tick을 돌린다."""
    w.state[CLEANER_NAME] = "IDLE"
    for _ in range(limit):
        w.step()
        if w.now > job.retry_at + 0.2:
            return
    raise AssertionError("retry_at was not reached")


# ---- 기본값과 설정 ----
def test_the_two_fixes_are_on_by_default():
    p = load_params()
    assert p.clean_edge_back_limit == 3
    assert p.clean_obstacle_body_check is True


def test_a_negative_edge_back_limit_is_refused():
    with pytest.raises(ValueError, match="clean_edge_back_limit"):
        replace(load_params(), clean_edge_back_limit=-1)


def test_old_parameter_files_without_the_new_keys_still_load(tmp_path):
    from fleet_core.common.params import DEFAULT_PARAMS
    text = "".join(line for line in DEFAULT_PARAMS.read_text(encoding="utf-8").splitlines(True)
                   if not line.startswith(("clean_edge_back_limit:", "clean_obstacle_body_check:")))
    path = tmp_path / "old.yaml"
    path.write_text(text, encoding="utf-8")
    p = load_params(path)
    assert p.clean_edge_back_limit == 3 and p.clean_obstacle_body_check is True


# ---- 1. V7: 물러나기 거절이 한도에 닿으면 그 다리를 포기하고 다음 다리로 ----
def _edge_deferred_and_back_refused(w, monkeypatch):
    """가장자리 다리 0 가운데에서 장애물로 미루고, 지나온 선 후진 길이 검사를 못 지나게 한다."""
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    plan = w.t._clean_plan
    pts = plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    assert job.leg.kind == EDGE and job.leg.line == 0
    here = w.pos[CLEANER_NAME]
    real = plan.edge_clear

    def refuse_back(path):
        # 지금 자리에서 다리 0 시작(재연결 점)으로 가는 후진 길만 거절한다(V7 v7_2 · v7_3)
        if math.dist(path[0], w.pos[CLEANER_NAME]) < 1e-9 and math.dist(path[-1], pts[0]) < 1e-9:
            return False
        return real(path)

    monkeypatch.setattr(plan, "edge_clear", refuse_back)
    _blocked(w, WAIT_S + 0.3, obstacle=(here[0] - 0.1, here[1], "unknown"))
    w.state[CLEANER_NAME] = "IDLE"
    assert job.edge_waiting == [0]
    return job, here, pts


def test_v7_a_refused_back_off_gives_up_the_edge_leg_and_goes_on(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    limit = w.params.clean_edge_back_limit
    for _ in range(round((limit * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
        if w.events("CLEAN_EDGE_BACK_GIVEN_UP"):
            break
    stuck = [e for e in w.events("CLEAN_STUCK") if "back off the edge" in e.detail]
    assert len(stuck) == limit and not _retreats(w)
    [note] = w.events("CLEAN_EDGE_BACK_GIVEN_UP")
    assert note.level == "WARN"
    # 남은 부분은 못 덮은 칸(다른 남긴 부분과 같음)
    [lost] = job.lost
    assert lost.what == "edge 0"
    assert note.detail == (
        f"edge 0: cannot back off the edge {limit} times (the way back does not pass the "
        f"sweep), gives up edge 0 this lap at ({here[0]:.3f}, {here[1]:.3f}), {lost.cells} "
        "cells left uncovered this lap, goes on with the next leg")
    assert job.edge_skipped == [0] and 0 not in job.edge_waiting and job.edge_trail is None
    # 다음 다리를 보낸다(같은 자리에 서 있지 않는다)
    for _ in range(5):
        w.step()
        if _sent(w, "edge 1 "):
            break
    assert _sent(w, "edge 1 ") and job.leg.kind == EDGE and job.leg.line == 1
    assert len([e for e in w.events("CLEAN_STUCK") if "back off the edge" in e.detail]) == limit


def test_v7_the_lap_finishes_with_the_given_up_edge_left_uncovered(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    for _ in range(round((w.params.clean_edge_back_limit * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
        if w.events("CLEAN_EDGE_BACK_GIVEN_UP"):
            break
    # 나머지 다리를 모두 끝낸다
    for _ in range(40):
        w.step()
        if job.leg is not None and job.leg.kind == EDGE and job.goal_id is not None:
            cmd = w.moves()[-1]
            w.pos[CLEANER_NAME] = cmd.path[-1][:2]
            w.report()
            w.finish(cmd.goal_id)
        if w.events("CLEAN_EDGE_DONE"):
            break
    [done] = w.events("CLEAN_EDGE_DONE")
    assert done.detail.endswith("skipped [0]")
    assert sorted(job.edge_done) == list(range(1, len(w.t._clean_plan.edges)))


def test_v7_limit_zero_keeps_the_old_endless_refusal(monkeypatch):
    w = _world(clean_edge_every=1, clean_edge_back_limit=0)
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    for _ in range(round((6 * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
    stuck = [e for e in w.events("CLEAN_STUCK") if "back off the edge" in e.detail]
    assert len(stuck) >= 6
    assert not w.events("CLEAN_EDGE_BACK_GIVEN_UP")
    assert job.edge_waiting == [0] and job.edge_trail is not None and job.edge_skipped == []


def test_v7_failed_back_off_goals_count_toward_the_limit():
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    pts = w.t._clean_plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    here = w.pos[CLEANER_NAME]
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    limit = w.params.clean_edge_back_limit
    for _ in range(limit):
        for _ in range(round((w.params.clean_retry_s + 0.5) / 0.1)):
            w.step()
            if job.leg is not None and job.leg.kind == EDGE_BACK and job.goal_id is not None:
                break
        assert job.leg.kind == EDGE_BACK
        w.t.on_move_result(CLEANER_NAME, _retreats(w)[-1].goal_id, False, "NAV_ABORTED")
        w.out += w.t.take_output()
    assert len(_retreats(w)) == limit
    [note] = w.events("CLEAN_EDGE_BACK_GIVEN_UP")
    assert note.detail.startswith(f"edge 0: cannot back off the edge {limit} times (NAV_ABORTED)")
    assert f"at ({here[0]:.3f}, {here[1]:.3f})" in note.detail
    assert 0 in job.edge_skipped and job.edge_trail is None


def test_v7_a_back_off_that_succeeds_resets_the_count(monkeypatch):
    w = _world(clean_edge_every=1)
    job = _lines_done(w)
    w.step()
    cmd = w.moves()[-1]
    pts = w.t._clean_plan.edges[0]
    _walk(w, cmd.path, _mid_edge(pts))
    w.finish(cmd.goal_id, False, "NAV_ABORTED")
    w.step()
    back = _retreats(w)[-1]
    w.t.on_move_result(CLEANER_NAME, back.goal_id, False, "NAV_ABORTED")
    w.out += w.t.take_output()
    assert job.edge_back_tries == 1
    for _ in range(round((w.params.clean_retry_s + 0.5) / 0.1)):
        w.step()
    back = _retreats(w)[-1]
    w.pos[CLEANER_NAME] = pts[0]
    w.report()
    w.t.on_move_result(CLEANER_NAME, back.goal_id, True, "")
    w.out += w.t.take_output()
    # 다음 가장자리 다리를 보내면 세기를 새로 한다
    w.step()
    assert job.leg.kind == EDGE and job.edge_back_tries == 0


# ---- 2. V3: 미룬 줄을 다시 보낼 때 알려진 장애물 몸 틈 안을 지나면 보내지 않는다 ----
def _v3_line2_blocked(w, seen=(0.42, 0.52), here=(0.49, 0.53)):
    """V3 판(v3_1 101.4 ~ 119.5 s): 줄 2로 가다 상자 동쪽 면 앞에서 막혀 줄 2를 통째로 남기고,
    줄 3은 그 점 둘레라 미룬다. 다른 줄은 끝낸 것으로 둔다."""
    k, a, b, line = w.to_line(2)
    job = w.job
    assert (k, a, b) == (2, *w.t._clean_plan.lines[2])
    job.queue = [3]
    job.done = [i for i in range(len(job.segs)) if i not in (2, 3)]
    w.pos[CLEANER_NAME] = here
    job.line_reached = False
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    assert [r.what for r in job.rests] == ["line 2"]
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.waiting == [3] and _notes(w, "line 3: near obstacle")
    return job


def test_v3_geometry_line_3_passes_inside_the_body_gap_of_the_reported_point():
    w = _world()
    plan = w.t._clean_plan
    a, b = plan.lines[3]
    from fleet_core.traffic.zone.cleaning import OBSTACLE_SIDE_M, _path_gap
    safe = plan.cov.body_half_width() + OBSTACLE_SIDE_M
    # 줄 3(y 0.5875)은 상자 위쪽 면(0.528)에서 중심 0.0595 m: 몸 반폭 0.056이면 틈 3.5 mm
    assert abs((a[1] - (BOX[1] + BOX_HALF)) - 0.0595) < 1e-3
    assert _path_gap((0.42, 0.52), [a, b]) < safe


def test_v3_a_deferred_line_inside_the_known_body_gap_is_not_sent_again():
    w = _world()
    job = _v3_line2_blocked(w)
    _past_retry(w, job)
    # 옛 동작: 점 기억을 지우고 줄 3을 그대로 보내 1.1 s 뒤 상자에 닿았다
    assert not _sent(w, "line 3 ")
    [note] = [e for e in _notes(w, "line 3:") if "body gap" in e.detail]
    assert note.level == "WARN"
    assert note.detail.startswith("line 3: known obstacle at (0.42, 0.52) within the body gap "
                                  "(0.076 m) of the line, skips the line")
    assert note.detail.endswith("retries once at the end of the lap")
    # 남은 부분처럼 못 덮은 칸으로 두고 바퀴 끝에 한 번 다시 간다(치운 상자면 그때 덮는다)
    [retry] = w.events("CLEAN_OBSTACLE_RETRY")
    assert "line 2 as line 14" in retry.detail and "line 3 as line 15" in retry.detail
    assert job.retry[15].seg == tuple(w.t._clean_plan.lines[3])


def test_v3_a_deferred_line_whose_way_to_the_start_crosses_the_body_gap_is_not_sent():
    w = _world()
    plan = w.t._clean_plan
    # 줄 1 시작 쪽에서 막혔다. 기억한 점은 줄 4에서는 0.12 m(몸 틈 밖)지만 줄 4 시작점으로 곧게 가는 길 위다
    k, a, b, line = w.to_line(1)
    job = w.job
    job.queue = [4]
    job.done = [i for i in range(len(job.segs)) if i not in (1, 4)]
    here = w.at(a, b, 0.07)
    w.pos[CLEANER_NAME] = here
    a4, b4 = plan.lines[4]
    seen = ((here[0] + a4[0]) / 2, (here[1] + a4[1]) / 2)
    from fleet_core.traffic.zone.cleaning import OBSTACLE_SIDE_M, _path_gap
    assert _path_gap(seen, [a4, b4]) > plan.cov.body_half_width() + OBSTACLE_SIDE_M
    _blocked(w, WAIT_S + 0.3, obstacle=(*seen, "unknown"))
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.waiting == [4]
    _past_retry(w, job)
    assert not _sent(w, "line 4 ")
    assert [e for e in _notes(w, "line 4:") if "of the way to its start" in e.detail]


def test_v3_a_deferred_line_clear_of_the_body_gap_is_still_sent():
    w = _world()
    # 점이 줄 3에서 0.0825 m(몸 틈 0.076 밖, v1_1 줄 7과 같은 거리)
    # 막힌 자리는 점에서 0.132 m(몸 틈 밖): 서 있는 자리가 틈 안이면 가는 길이 틈 안이라 보내지 않는다
    job = _v3_line2_blocked(w, seen=(0.42, 0.505), here=(0.55, 0.53))
    _past_retry(w, job)
    assert _sent(w, "line 3 ")
    assert not [e for e in w.events("CLEAN_OBSTACLE") if "body gap" in e.detail]


def test_v3_body_check_off_keeps_the_old_resend():
    w = _world(clean_obstacle_body_check=False)
    job = _v3_line2_blocked(w)
    _past_retry(w, job)
    assert _sent(w, "line 3 ")


def test_v3_the_body_check_needs_skip_rest():
    # 12-03 동작(남은 부분 건너뛰기 끔)은 바퀴 끝 다시 시도가 없어 미룬 줄을 다시 보내 가서 본다
    w = World(params=replace(load_params(), clean_static_obstacle=True,
                             clean_obstacle_wait_s=WAIT_S))
    k, a, b, line = w.to_line(2)
    job = w.job
    job.queue = [3]
    job.done = [i for i in range(len(job.segs)) if i not in (2, 3)]
    w.pos[CLEANER_NAME] = (0.49, 0.53)
    _blocked(w, WAIT_S + 0.3, obstacle=(0.42, 0.52, "unknown"))
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.waiting == [2, 3]
    _past_retry(w, job)
    # 점 위를 지나는 줄 2를 다시 보낸다(첫 보냄과 다시 보냄 둘)
    assert len(_sent(w, "line 2 ")) == 2
    assert not [e for e in w.events("CLEAN_OBSTACLE") if "body gap" in e.detail]


def test_v3_the_lap_end_retry_forgets_the_body_points():
    # 다시 시도 줄은 막혔던 자리를 지나 치워졌는지 본다(V2): 그 전에 본 점으로 막지 않는다
    w = _world()
    job = _v3_line2_blocked(w)
    _past_retry(w, job)
    assert job.leg.line == 14 and job.bodies == []


def test_v3_a_retry_line_inside_the_known_body_gap_is_lost_not_sent():
    w = _world()
    job = _v3_line2_blocked(w)
    _past_retry(w, job)
    # 다시 시도 줄 14(줄 2)를 보냈다. 그 줄이 다시 막혀 줄 15(줄 3의 다시 시도)를 미룬다
    assert job.leg is not None and job.leg.line == 14
    w.pos[CLEANER_NAME] = (0.49, 0.53)
    _blocked(w, WAIT_S + 0.3, obstacle=(0.42, 0.52, "unknown"))
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert job.waiting == [15]
    _past_retry(w, job)
    assert not _sent(w, "line 15 ")
    [note] = [e for e in _notes(w, "line 15 (retry of line 3):") if "body gap" in e.detail]
    assert "retry failed" in note.detail and note.detail.endswith("cells left uncovered this lap")
    assert "line 15 (retry of line 3)" in [r.what for r in job.lost]


# ---- Codex 검토(12-06): 몸 틈 검사의 엄격함 · 둥근 모서리 · 다시 보는 줄 표시 ----
class _Leg:
    def __init__(self, points):
        self.points = points


def _body_check(w, k, here, points, bodies):
    m = w.t._robots[CLEANER_NAME]
    m.x, m.y = here
    w.job.bodies = list(bodies)
    return w.t._body_refusal(m, w.job, k, _Leg([here, *points]))


def test_v3_standing_inside_the_body_gap_refuses_even_a_way_that_moves_away():
    # 계약: 줄 시작점으로 가는 길이 몸 틈 안을 지나면 보내지 않는다(이미 안에 서 있어도)
    w = _world()
    from fleet_core.traffic.zone.cleaning import OBSTACLE_SIDE_M, _path_gap
    safe = w.t._clean_plan.cov.body_half_width() + OBSTACLE_SIDE_M
    w.to_line(3)
    a, b = w.job.segs[3]
    here = (a[0] + 0.30, a[1] - 0.20)
    q = (here[0] + 0.05, here[1])  # 지금 자리에서 0.05 m, 줄과 가는 길의 나머지에서는 멀다
    assert _path_gap(q, [a, b]) > safe
    assert _body_check(w, 3, here, [a, b], [q]).endswith("of the way to its start")


def test_v3_the_body_check_sees_the_rounded_corner_of_the_way():
    # plan.clear처럼 모서리를 둥글게 바꾼 길을 본다: 꺾은선은 틈 밖이어도 둥근 모서리가 안쪽으로 들어온다
    w = _world()
    plan = w.t._clean_plan
    from fleet_core.traffic.zone.cleaning import OBSTACLE_SIDE_M, _path_gap
    safe = plan.cov.body_half_width() + OBSTACLE_SIDE_M
    w.to_line(3)
    a, b = w.job.segs[3]
    here = (a[0] + 0.6, a[1] - 0.4 + 0.4)
    corner = (a[0] + 0.6, a[1] - 0.4)
    way = [here, corner, (a[0], a[1] - 0.4), a]
    # 꺾은 자리 안쪽 이등분선 위의 점(두 변에서 safe보다 1.4 mm 멀다)
    d = safe * math.sqrt(2) + 0.002
    q = (corner[0] - d / math.sqrt(2), corner[1] + d / math.sqrt(2))
    assert _path_gap(q, way) >= safe and _path_gap(q, [a, b]) >= safe
    assert _path_gap(q, plan.cov.rounded(way, plan.radius)) < safe
    assert _body_check(w, 3, here, [*way[1:], b], [q]).endswith("of the way to its start")


def test_v3_a_new_lap_forgets_which_lines_were_being_sent_again():
    # 다시 보는 줄 표시가 다음 바퀴로 넘어가면 처음 보내는 줄에도 몸 틈 검사가 걸린다
    w = _world()
    w.to_line(3)
    w.job.resend = {3}
    w.t._clean_carry_lap(w.t._robots[CLEANER_NAME], w.job, w.now)
    assert w.job.resend == set()


# ---- 조정자 결정 (b)(12-06): 포기 뒤 가장자리를 벗어나는 첫 구간도 쓸기 검사를 지나야 다음 다리로 ----
def test_v7_after_giving_up_it_stands_still_while_the_escape_fails_the_sweep(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    plan = w.t._clean_plan
    refuse_back = plan.edge_clear

    def refuse_from_here(path):
        # 지금 자리에서 나가는 길은 모두 거절한다(상자가 아직 있다)
        if math.dist(path[0], w.pos[CLEANER_NAME]) < 1e-9:
            return False
        return refuse_back(path)

    monkeypatch.setattr(plan, "edge_clear", refuse_from_here)
    for _ in range(round((w.params.clean_edge_back_limit * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
        if w.events("CLEAN_EDGE_BACK_GIVEN_UP"):
            break
    sent = len(w.events("CLEAN_SENT"))
    for _ in range(50):
        w.step()
    assert len(w.events("CLEAN_SENT")) == sent and job.leg is None
    [note] = w.events("CLEAN_EDGE_STRANDED")
    assert note.level == "WARN"
    assert note.detail == (
        f"edge 0: gave up edge 0 but cannot leave the edge at ({here[0]:.3f}, {here[1]:.3f}) "
        "without passing the sweep check, stands still and checks again every tick")
    # 길이 열리면(상자를 치움) 다음 다리로 간다
    monkeypatch.setattr(plan, "edge_clear", refuse_back)
    for _ in range(5):
        w.step()
        if _sent(w, "edge 1 "):
            break
    assert _sent(w, "edge 1 ") and len(w.events("CLEAN_EDGE_STRANDED")) == 1


def test_v7_the_escape_checked_is_the_segment_that_would_be_sent(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    plan = w.t._clean_plan
    inner = plan.edge_clear
    seen = []

    def spy(path):
        seen.append([tuple(p) for p in path])
        return inner(path)

    monkeypatch.setattr(plan, "edge_clear", spy)
    for _ in range(round((w.params.clean_edge_back_limit * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
        if w.events("CLEAN_EDGE_BACK_GIVEN_UP"):
            break
    for _ in range(5):
        w.step()
        if _sent(w, "edge 1 "):
            break
    first = plan.escape(here)
    assert first is not None and [tuple(here), tuple(first)] in seen
    assert [tuple(p[:2]) for p in w.moves()[-1].path[:2]] == [tuple(here), tuple(first)]


# ---- Codex 검토((b) 1회차): 서 있는 동안 어떤 길로도 쓸기 검사 없이 움직이지 않는다 ----
def _stranded(w, monkeypatch, refuse=True):
    """edge 0을 포기하고 가장자리 위에 선 채(edge_stranded). refuse면 지금 자리에서 나가는 길을 모두 거절한다."""
    job, here, pts = _edge_deferred_and_back_refused(w, monkeypatch)
    plan = w.t._clean_plan
    refuse_back = plan.edge_clear

    def refuse_from_here(path):
        if math.dist(path[0], w.pos[CLEANER_NAME]) < 1e-9:
            return False
        return refuse_back(path)

    if refuse:
        monkeypatch.setattr(plan, "edge_clear", refuse_from_here)
    w.t._robots[CLEANER_NAME].retry_at = 0.0
    for _ in range(round((w.params.clean_edge_back_limit * w.params.clean_retry_s + 1.0) / 0.1)):
        w.step()
        if w.events("CLEAN_EDGE_BACK_GIVEN_UP"):
            break
    assert job.edge_stranded == 0
    return job, here, plan, refuse_back


def test_v7_a_stranded_cleaner_does_not_make_way_even_when_homing(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch)
    job.homing = True
    sent = len(w.events("CLEAN_SENT"))
    from types import SimpleNamespace
    m, other = w.t._robots[CLEANER_NAME], SimpleNamespace(name="pode1")
    # 비키지 못한다(False): 운반 로봇이 움직이지 않을 청소 로봇을 끝없이 기다리지 않게
    assert w.t._clean_make_way(m, other, "test") is False
    w.step()
    assert len(w.events("CLEAN_SENT")) == sent and job.leg is None


def test_v7_a_stranded_homing_cleaner_does_not_yield_to_a_robot_waiting_for_its_node(monkeypatch):
    # 비키기 v2 합침 검토: 집으로 가다 쥔 지점을 기다리는 로봇에게 비키는 길(_clean_idle_meeting →
    # _clean_yield_home_now)은 _clean_make_way를 거치지 않는다. 서 있는 동안은 거기서도 비키기 다리를
    # 잡지(지점을 쥐지) 않고 비켰다고 알리지 않는다
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch)
    job.homing = True
    from types import SimpleNamespace
    m, other = w.t._robots[CLEANER_NAME], SimpleNamespace(name="pode1")
    first = plan.escape(here) or (here[0], here[1] + 0.05)
    monkeypatch.setattr(w.t, "_clear_of", lambda m, other: False)
    monkeypatch.setattr(w.t, "_clean_yield_leg", lambda m, other: w.t._leg(
        "yield", "clean_yield", [here, first], None))
    held = set(w.t.grants.nodes_of(CLEANER_NAME))
    yields = job.yields
    assert w.t._clean_yield_home_now(m, job, other, "test") is False
    out = w.t.take_output()
    assert not [o for o in out if getattr(o, "code", "") == "CLEAN_YIELD"]
    assert job.yields == yields and set(w.t.grants.nodes_of(CLEANER_NAME)) == held
    assert job.edge_stranded == 0 and job.leg is None


def test_v7_a_stranded_cleaner_sends_only_a_leg_that_starts_with_the_checked_escape(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch, refuse=False)
    m = w.t._robots[CLEANER_NAME]
    first = plan.escape(here)
    assert first is not None
    sent = len(w.events("CLEAN_SENT"))
    # 쓸기 검사를 지난 첫 구간이 아닌 길(예: 붙어 서기 길)은 보내지 않는다
    from fleet_core.traffic.zone.cleaning import LINE
    other = w.t._leg(LINE, "clean_line_0", [here, (here[0] - 0.2, here[1] + 0.3)], None, 0)
    w.t._clean_send(m, job, other)
    w.out += w.t.take_output()
    assert len(w.events("CLEAN_SENT")) == sent and job.edge_stranded == 0


def test_v7_stranded_holds_even_inside_the_on_edge_tolerance(monkeypatch):
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch)
    # 위치가 on_edge 여유(1 cm) 안으로 바뀌어도 벗어나는 첫 구간이 남아 있으면 검사를 지나야 한다
    monkeypatch.setattr(plan, "on_edge", lambda p: False)
    sent = len(w.events("CLEAN_SENT"))
    for _ in range(20):
        w.step()
    assert len(w.events("CLEAN_SENT")) == sent and job.edge_stranded == 0


def test_v7_while_still_marked_stranded_it_does_not_make_way_even_if_the_escape_passes(monkeypatch):
    # Codex 검토((b) 2회차): 비키기 길은 첫 구간으로 시작하지 않아 _clean_send가 보내지 않는다. 비켰다고 하지 않는다
    from types import SimpleNamespace
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch, refuse=False)
    m = w.t._robots[CLEANER_NAME]
    assert plan.edge_clear([here, plan.escape(here)])
    assert w.t._clean_make_way(m, SimpleNamespace(name="pode1"), "test") is False


def _meeting(w, monkeypatch):
    """운반 로봇과 만나는 중인 것으로 만든다(_clean_meeting이 늘 만남을 돌려준다)."""
    from types import SimpleNamespace
    other = SimpleNamespace(name="pode1")
    monkeypatch.setattr(w.t, "_clean_meeting", lambda m, job: (other, "test"))


def test_v7_stranded_cleaner_leaves_by_the_checked_escape_even_while_meeting_a_carrier(monkeypatch):
    # Codex 검토((b) 3회차): 만남 처리가 True를 돌려 메인 틱이 벗어나는 다리를 못 만들던 결함
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch, refuse=False)
    _meeting(w, monkeypatch)
    sent = len(w.events("CLEAN_SENT"))
    first = plan.escape(here)
    assert first is not None
    # Codex 검토(고칠 안 1 · 2회차): 보내기 전에 그 첫 구간이 쓸기 검사를 지났는지도 본다. w.events는 틱이 끝난 뒤에
    # 갱신되므로, 순서는 이 틱 안에서 관제 출력 버퍼(_out)에 쌓인 청소 로봇 이동 명령 수로 잡는다(보내기 전이면 0)
    from fleet_core.common.commands import MoveCmd
    checked, sweep = [], plan.edge_clear
    def watched(pts):
        ok = sweep(pts)
        cmds = sum(isinstance(o, MoveCmd) and o.robot == CLEANER_NAME for o in w.t._out)
        checked.append(([tuple(q[:2]) for q in pts], ok, cmds))
        return ok
    monkeypatch.setattr(plan, "edge_clear", watched)
    w.step()
    assert len(w.events("CLEAN_SENT")) == sent + 1
    assert [tuple(p[:2]) for p in w.moves()[-1].path[:2]] == [tuple(here), tuple(first)]
    assert ([tuple(here), tuple(first)], True, 0) in checked


def test_v7_stranded_cleaner_stays_while_meeting_a_carrier_if_the_escape_fails_the_sweep_check(monkeypatch):
    # 고치기 전에도 통과한다: 검사를 못 지나면 _clean_edge_off가 만남 처리보다 먼저 세운다. 그 차례가 바뀌어
    # 만남 처리가 검사 없이 무언가를 보내게 되는 회귀를 잡으려는 시험이다(Codex 검토, 고칠 안 1회차)
    w = _world(clean_edge_every=1)
    job, here, plan, refuse_back = _stranded(w, monkeypatch)
    _meeting(w, monkeypatch)
    sent = len(w.events("CLEAN_SENT"))
    for _ in range(20):
        w.step()
    assert len(w.events("CLEAN_SENT")) == sent and job.edge_stranded == 0
