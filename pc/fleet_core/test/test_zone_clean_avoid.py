"""clean_avoid: 청소 줄 위 장애물을 비용 지도로 보고 닿기 전에 멈추고, 같은 줄 너머 빈자리로 돌아간다.

교통 층(ZoneTraffic)만 v7 지도로 세우고 보고 · 결과 · 비용 지도를 손으로 넣는다(test_zone_cleaning의 World).
"""
from __future__ import annotations

import math
from dataclasses import replace

from fleet_core.common.commands import CancelCmd, EventOut
from fleet_core.common.params import load_params
from fleet_core.traffic.zone.clean_avoid import LethalMap, unknown_lethal, walk
from fleet_core.traffic.zone.cleaning import BACK, LINES
from test_zone_cleaning import CLEANER_NAME, World

RES = 0.025


def _world(**over):
    return World(params=replace(load_params(), clean_avoid=True, **over))


def _lmap(w, rects, at=None, walls=True):
    """rects: [(x0, y0, x1, y1)] 안에 중심이 든 칸을 치명 칸으로. walls면 바깥 벽 · 진열대도 찍는다."""
    plan = w.t._clean_plan
    x0, y0, x1, y1 = plan.grid.box
    ox, oy = x0 - 0.05, y0 - 0.05
    width, height = math.ceil((x1 - x0 + 0.1) / RES), math.ceil((y1 - y0 + 0.1) / RES)
    solid = list(rects) + (list(plan.solids) if walls else [])
    cells = set()
    for j in range(height):
        for i in range(width):
            cx, cy = ox + (i + 0.5) * RES, oy + (j + 0.5) * RES
            out = cx < x0 or cx > x1 or cy < y0 or cy > y1
            if (walls and out) or any(r[0] <= cx <= r[2] and r[1] <= cy <= r[3] for r in solid):
                cells.add(j * width + i)
    return LethalMap(RES, ox, oy, width, height, frozenset(cells), w.now if at is None else at)


def _box(c, half=0.04):
    return (c[0] - half, c[1] - half, c[0] + half, c[1] + half)


def _feed(w, rects, **kw):
    w.t.on_costmap(CLEANER_NAME, _lmap(w, rects, **kw))


def _go_around(w, a, b, nav, c):
    """돌아가는 다리를 상자 옆으로 지나 복귀점에서 끝낸다."""
    span = math.dist(a, b)
    u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span)
    for side in (0.20, 0.25):
        w.pos[CLEANER_NAME] = (c[0] - u[1] * side, c[1] + u[0] * side)
        w.step()
    w.pos[CLEANER_NAME] = (nav.x, nav.y)
    w.step()
    w.finish(nav.goal_id)


def _codes(w):
    return [o.code for o in w.out if isinstance(o, EventOut) and o.robot == CLEANER_NAME]


def test_lethal_map_runs_and_known_cells():
    lm = LethalMap.from_runs(0.1, 0.0, 0.0, 4, 3, [(0, 2), (9, 1)])
    assert lm.cells == frozenset({0, 1, 9})
    assert math.dist(lm.centre(9), (0.15, 0.25)) < 1e-9
    floor = lambda c: True  # noqa: E731
    assert unknown_lethal(lm, (0.05, 0.05), 0.1, floor) is not None
    # 바닥이 아닌 칸(지도에 있는 것)은 뺀다
    assert unknown_lethal(lm, (0.05, 0.05), 0.1, lambda c: c[0] > 1.0) is None
    # 다른 로봇 둘레는 뺀다
    assert unknown_lethal(lm, (0.05, 0.05), 0.1, floor, [((0.1, 0.1), 0.2)]) is None


def test_walk_samples_a_polyline_to_its_end():
    pts = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    got = walk(pts, 0.9, 1.2, 0.1)
    assert [round(s, 2) for s, _ in got] == [0.9, 1.0, 1.1, 1.2]
    assert math.dist(got[-1][1], (1.0, 0.2)) < 1e-9


def test_walls_and_shelves_alone_never_stop_a_line():
    w = _world()
    plan = w.t._clean_plan
    lm = _lmap(w, [])
    m = w.t._robots[CLEANER_NAME]
    for a, b in plan.lines:
        for _, q in walk([a, b], 0.0, math.dist(a, b), RES):
            assert w.t._avoid_lethal(m, lm, q, w.params.footprint_radius_m) is None


def test_a_box_ahead_stops_the_line_and_goes_around_to_the_first_free_spot():
    w = _world()
    k, a, b, line = w.to_line()
    c = w.at(a, b, 0.30)
    _feed(w, [_box(c)])
    w.step()
    assert any(isinstance(o, CancelCmd) and o.robot == CLEANER_NAME for o in w.out)
    assert "CLEAN_AVOID_STOP" in _codes(w) and "CLEAN_AVOID_AROUND" in _codes(w)
    nav = w.moves("nav_goal")[-1]
    s_back = math.dist(a, (nav.x, nav.y))
    # 상자 끝(0.34) + 몸 반지름 0.085 + 여유 0.03 너머의 첫 칸
    assert 0.34 + 0.115 - RES <= s_back <= 0.34 + 0.115 + 2 * RES
    d = w.job.detour
    assert d.avoid and d.line == k
    # 돌아간 뒤 같은 줄을 복귀점부터 잇고, 건너뛴 구간을 바퀴 끝 다시 시도로 남긴다
    _go_around(w, a, b, nav, c)
    assert "CLEAN_AVOID_GAP" in _codes(w)
    assert w.job.avoid_gaps and w.job.avoid_gaps[0][0] == k
    w.step()
    again = w.moves("follow_path")[-1]
    assert again.target_id == f"clean_line_{k}"
    assert math.dist(again.path[0][:2], (nav.x, nav.y)) < 0.05


def test_a_box_beyond_the_look_does_not_stop():
    w = _world()
    k, a, b, line = w.to_line()
    _feed(w, [_box(w.at(a, b, 0.60))])
    w.step()
    assert "CLEAN_AVOID_STOP" not in _codes(w)
    assert w.job.leg is not None and w.job.leg.line == k


def test_an_old_costmap_is_not_used():
    w = _world()
    k, a, b, line = w.to_line()
    _feed(w, [_box(w.at(a, b, 0.30))], at=w.now - w.params.clean_avoid_map_age_s - 0.5)
    w.step()
    assert "CLEAN_AVOID_STOP" not in _codes(w)


def test_off_by_default_even_with_a_costmap():
    w = World()
    assert not w.params.clean_avoid
    k, a, b, line = w.to_line()
    _feed(w, [_box(w.at(a, b, 0.30))])
    w.step()
    assert "CLEAN_AVOID_STOP" not in _codes(w)


def test_no_free_spot_skips_the_rest_and_goes_to_the_next_line():
    w = _world()
    k, a, b, line = w.to_line()
    span = math.dist(a, b)
    u = ((b[0] - a[0]) / span, (b[1] - a[1]) / span)
    # 0.26 m부터 줄 끝까지 막는 긴 물건(줄 축 둘레 0.04)
    lo, hi = w.at(a, b, 0.26), b
    rect = (min(lo[0], hi[0]) - 0.04, min(lo[1], hi[1]) - 0.04,
            max(lo[0], hi[0]) + 0.04 * abs(u[0]) + 0.04, max(lo[1], hi[1]) + 0.04)
    _feed(w, [rect])
    w.step()
    codes = _codes(w)
    assert "CLEAN_AVOID_STOP" in codes and "CLEAN_AVOID_GAP" in codes
    assert "CLEAN_AVOID_AROUND" not in codes
    gap = next(o for o in w.out if isinstance(o, EventOut) and o.code == "CLEAN_AVOID_GAP")
    assert "no free spot beyond" in gap.detail
    assert k not in w.job.queue and k not in w.job.waiting
    assert w.job.leg is None or w.job.leg.line != k
    nxt = w.moves("follow_path")[-1]
    assert nxt.target_id != f"clean_line_{k}"


def test_lap_end_retries_each_gap_once_then_gives_up_with_clean_skipped():
    w = _world()
    job = w.job
    k, a, b, line = w.to_line()
    c = w.at(a, b, 0.30)
    rect = _box(c)
    _feed(w, [rect])
    w.step()
    nav = w.moves("nav_goal")[-1]
    _feed(w, [rect])
    _go_around(w, a, b, nav, c)
    gaps = list(job.avoid_gaps)
    assert gaps
    # 나머지 줄을 다 끝낸 것으로 둔다
    job.queue, job.waiting = [], []
    w.t._cancel_goal(w.t._robots[CLEANER_NAME])
    job.goal_id, job.leg = None, None
    w.state[CLEANER_NAME] = "IDLE"
    w.step()
    assert _codes(w).count("CLEAN_AVOID_RETRY") == len(gaps)
    retry = w.moves("follow_path")[-1]
    idx = job.leg.line
    assert idx in job.avoid_retry and job.avoid_retry[idx][0] == k
    # 다시 시도 줄 앞에 아직 상자가 있으면 돌아가지 않고 CLEAN_SKIPPED
    p0 = job.avoid_retry[idx][1]
    w.pos[CLEANER_NAME] = p0
    w.state[CLEANER_NAME] = "MOVING"
    _feed(w, [rect])
    w.step()
    assert "CLEAN_SKIPPED" in _codes(w)
    assert _codes(w).count("CLEAN_AVOID_AROUND") == 1
    assert retry.target_id == f"clean_line_{idx}"
    # 다시 시도는 한 번뿐: 다음 바퀴 끝 판단에서 새 시도를 만들지 않는다
    assert job.avoid_retried and not job.avoid_gaps


def test_a_failed_go_around_leg_skips_the_rest_of_the_line():
    w = _world()
    k, a, b, line = w.to_line()
    _feed(w, [_box(w.at(a, b, 0.30))])
    w.step()
    nav = w.moves("nav_goal")[-1]
    w.finish(nav.goal_id, success=False, reason="ABORTED")
    codes = _codes(w)
    assert "CLEAN_DETOUR_FAILED" in codes and "CLEAN_AVOID_GAP" in codes
    assert "CLEAN_LINE_DEFERRED" not in codes
    assert k not in w.job.waiting and w.job.detour is None


def test_a_box_on_the_way_home_stops_and_hands_over_to_a_nav2_goal():
    w = _world()
    job = w.job
    w.to_line()
    w.t._cancel_goal(w.t._robots[CLEANER_NAME])
    job.goal_id, job.leg = None, None
    job.queue, job.waiting, job.stage = [], [], BACK
    w.step()
    back = w.moves("follow_path")[-1]
    assert job.leg is not None and job.leg.kind == BACK
    pts = list(job.leg.points)
    here = pts[0]
    w.pos[CLEANER_NAME] = here
    w.state[CLEANER_NAME] = "MOVING"
    q = walk(pts, 0.25, 0.25, RES)
    if not q:
        return  # 집 다리가 너무 짧으면 볼 것이 없다
    _feed(w, [_box(q[0][1])])
    w.step()
    assert "CLEAN_AVOID_STOP" in _codes(w)
    assert job.back_nav and job.leg is None
    assert back.target_id


def test_a_refused_leg_leaves_an_event_once_and_stuck_follows_only_with_the_switch():
    for switch in (False, True):
        w = _world(clean_stuck_on_refusal=switch)
        job, m = w.job, w.t._robots[CLEANER_NAME]
        w.to_line()
        w.t._cancel_goal(m)
        job.goal_id, job.leg = None, None
        job.queue, job.waiting, job.stage = [], [], BACK
        w.state[CLEANER_NAME] = "IDLE"
        # 집 다리를 늘 거절하게 만든다
        w.t._clean_admit = lambda m_, leg, leaving="": (leg, "W is in WORK_DOCK, not a shared zone")
        for _ in range(round((w.params.clean_stuck_s + 1.0) / 0.1)):
            w.step()
        codes = _codes(w)
        assert codes.count("CLEAN_LEG_REFUSED") == 1
        assert ("CLEAN_STUCK" in codes) == switch
        assert job.stage == BACK and job.stage != LINES
