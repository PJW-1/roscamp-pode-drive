"""헤드리스 세계가 nav_goal 조각에서 따라가는 길을 관제에 알린다(로봇의 move_plan 보고 흉내, H4)."""
from __future__ import annotations

import math

from fake_robots.world.world import ZoneWorld
from fleet_core.fleet_map.geometry import point_segment_distance

ROBOTS = {"pode1": "P-1", "pode2": "P-2"}


def _run(on: bool, seconds: float = 60.0):
    w = ZoneWorld(layout="v7", seed=3, robots=dict(ROBOTS),
                  overrides={"clean_band_from_plan": on})
    calls, poses, real = [], [], w.manager.on_move_plan

    def spy(robot, order_id, seq_id, points):
        r = w.robots[robot]
        calls.append((w.t, robot, order_id, seq_id, [tuple(p) for p in points]))
        poses.append((r.x, r.y))
        real(robot, order_id, seq_id, points)

    w.manager.on_move_plan = spy
    w.run(seconds)
    return w, calls, poses


def test_off_no_plan_is_reported():
    _, calls, _ = _run(False)
    assert calls == []


def test_on_a_nav_goal_segment_reports_its_way_once_and_clears_it_at_the_end():
    w, calls, poses = _run(True)
    plans = [(c, at) for c, at in zip(calls, poses) if c[4]]
    assert plans
    for (_, robot, order_id, seq, points), at in plans:
        assert order_id.startswith(robot + "-") and seq >= 1
        assert 2 <= len(points) <= 40
        # 길은 보고할 때의 로봇 자리 근처에서 시작한다
        assert min(point_segment_distance(at, a, b)
                   for a, b in zip(points, points[1:])) < 0.05
        assert all(math.isfinite(v) for p in points for v in p)
    # 길이 바뀌지 않으면 조각마다 한 번만 보낸다(1 Hz 보고가 아니다)
    keys = [(c[1], c[2], c[3]) for c, _ in plans]
    assert len(keys) < 3 * len(set(keys))
    # 끝난 조각은 빈 목록으로 지운다
    cleared = {(c[1], c[2], c[3]) for c in calls if not c[4]}
    done = {k for k in set(keys)
            if w.traffic._robots[k[0]].move_order is None
            or w.traffic._robots[k[0]].move_order.id != k[1]
            or w.traffic._robots[k[0]].move_order.done_seq >= k[2]}
    assert done and done <= cleared


def test_the_reported_way_is_the_plan_the_fleet_keeps_for_the_running_segment():
    w, calls, _ = _run(True, 12.0)
    for name in ROBOTS:
        m = w.traffic._robots[name]
        nav = w.traffic._nav_way(m)
        if nav is not None:
            assert m.plan is not None and nav[1][0] == (m.x, m.y)
            return
    raise AssertionError("no robot was on a nav_goal segment with a usable plan at 12 s")
