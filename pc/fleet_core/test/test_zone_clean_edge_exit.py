"""가장자리 다리의 출구 꼬리(보고서 11.8): Nav2가 멈추는 자리가 가장자리 선 밖이어야 한다.

다리 끝 재연결 점 0.05 m 앞(Nav2 goal xy 허용치)에서 성공으로 멈추면, 그 자리가 벽 쪽이면 마치기·물러나기로
가고 물러나기가 끝난 방향에서 다음 다리를 제자리 돌기로 시작한다(v7 edge 2 → edge 3, 2.5~2.7 s).
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml
from fleet_core import coverage as cov
from fleet_core.common.commands import RetreatCmd
from fleet_core.traffic.zone.cleaning import EDGE, EDGE_BACK, EDGE_OFF_M
from test_zone_clean_edge import _drive, _lines_done, _world
from test_zone_cleaning import CLEANER_NAME

ROOT = Path(__file__).resolve().parents[3]
_CTL = yaml.safe_load((ROOT / "pode/pode_nav_config/params/nav2_params.yaml").read_text(
    encoding="utf-8"))["controller_server"]["ros__parameters"]
_FW = yaml.safe_load((ROOT / "pode/pode_follow_wall/params/cleaner_follow_wall.yaml").read_text(
    encoding="utf-8"))["controller_server"]["ros__parameters"]["FollowWall"]["rpp"]
STOP_M = _CTL["general_goal_checker"]["xy_goal_tolerance"]
ROTATE_MIN = _FW["rotate_to_heading_min_angle"]  # 이보다 큰 carrot 각이면 제자리에서 돈다
LOOKAHEAD_M = _FW["min_lookahead_dist"]  # 멈춘 자리에서 출발할 때의 carrot 거리


def _dense(pts, radius, step=0.001):
    r = cov.rounded([p[:2] for p in pts], radius)
    out = []
    for a, b in zip(r, r[1:], strict=False):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return [*out, r[-1]]


def _stop(plan, pts):
    """둥글린 경로에서 끝 xy 허용치 원에 처음 드는 점과 그 자리 진행 방향."""
    d = _dense(pts, plan.radius)
    i = next(i for i, p in enumerate(d) if math.dist(p, d[-1]) <= STOP_M)
    a, b = d[max(i - 1, 0)], d[i]
    return b, math.atan2(b[1] - a[1], b[0] - a[0])


def _carrot_angle(plan, path, here, yaw):
    """멈춘 자리에서 보낸 경로의 LOOKAHEAD_M 앞 점까지의 각(RPP 제자리 돌기 판단)."""
    d = _dense([here, *[p[:2] for p in path]], plan.radius)
    c = next((p for p in d if math.dist(p, here) >= LOOKAHEAD_M), d[-1])
    return abs(math.remainder(math.atan2(c[1] - here[1], c[0] - here[0]) - yaw, math.tau))


def _toward_wall(plan, p, m):
    """가장 가까운 바깥 벽 쪽으로 m 옮긴 점."""
    x0, y0, x1, y1 = plan.grid.box
    gaps = {(-1, 0): p[0] - x0, (1, 0): x1 - p[0], (0, -1): p[1] - y0, (0, 1): y1 - p[1]}
    dx, dy = min(gaps, key=gaps.get)
    return (p[0] + dx * m, p[1] + dy * m)


# ---- 멈추는 자리는 FollowWall 보정 폭(2 cm)만큼 벽 쪽이어도 가장자리 선 밖 ----
def test_every_v7_edge_leg_stops_off_the_edge_with_room_for_the_correction():
    plan = _world().t._clean_plan
    assert plan.edges
    for k, pts in enumerate(plan.edges):
        stop, _ = _stop(plan, pts)
        slack = cov.segment_slack(plan.grid, stop, stop)
        assert slack >= -EDGE_OFF_M + cov.EDGE_CORRECTION_M - 1e-9, (k, stop, slack)


# ---- 출구 꼬리도 다리와 같은 쓸기 검사를 지나고 끝은 청소 격자 빈칸 중심 ----
def test_every_v7_edge_leg_passes_the_sweep_and_ends_on_a_free_cell():
    plan = _world().t._clean_plan
    for k, pts in enumerate(plan.edges):
        assert plan.edge_clear(pts), k
        c = plan.grid.cell(pts[-1])
        assert c is not None and plan.free[c[1], c[0]], k
        assert math.dist(plan.grid.centre(c), pts[-1]) < 1e-9, k


# ---- v7 edge 2: 보정 폭만큼 벽 쪽에서 멈춰도 물러나지 않고 edge 3을 제자리 돌기 없이 시작 ----
def test_the_v7_edge_2_stopping_wall_side_goes_on_to_edge_3_without_backing_off():
    w = _world()
    job = _lines_done(w)
    plan = w.t._clean_plan
    for k in (0, 1):
        w.step()
        assert job.leg.line == k
        _drive(w, w.moves()[-1])
    w.step()
    cmd = w.moves()[-1]
    assert job.leg.kind == EDGE and job.leg.line == 2
    stop, yaw = _stop(plan, cmd.path)
    here = _toward_wall(plan, stop, cov.EDGE_CORRECTION_M)
    w.pos[CLEANER_NAME] = here
    w.report()
    w.finish(cmd.goal_id)
    w.step()
    w.step()
    assert not [o for o in w.out if isinstance(o, RetreatCmd)]
    assert not w.events("CLEAN_EDGE_BACK")
    assert 2 in job.edge_done and job.leg.kind == EDGE and job.leg.line == 3
    nxt = w.moves()[-1]
    assert nxt.goal_id != cmd.goal_id
    assert _carrot_angle(plan, nxt.path, here, yaw) < ROTATE_MIN


# ---- 모든 다리: 계획대로 멈춘 자리에서 다음 다리로 갈 때 물러나기가 없다 ----
def test_every_v7_edge_leg_ends_without_a_back_off_when_it_stops_at_the_nav2_tolerance():
    w = _world()
    job = _lines_done(w)
    plan = w.t._clean_plan
    for k in range(len(plan.edges)):
        w.step()
        assert job.leg.kind == EDGE and job.leg.line == k
        cmd = w.moves()[-1]
        here, _ = _stop(plan, cmd.path)
        w.pos[CLEANER_NAME] = here
        w.report()
        w.finish(cmd.goal_id)
        assert k in job.edge_done and job.edge_end is None, k
    w.step()
    assert not w.events("CLEAN_EDGE_BACK") and job.leg.kind != EDGE_BACK


# ---- 관제가 쓰는 멈춤 허용치는 Nav2 goal checker 값과 같다 ----
def test_the_stop_tolerance_matches_the_nav2_goal_checkers():
    from fleet_core.traffic.zone.cleaning import EDGE_STOP_M
    for name in ("general_goal_checker", "free_heading_goal_checker"):
        assert EDGE_STOP_M == _CTL[name]["xy_goal_tolerance"], name


# ---- 멈춤 자리: 양 끝이 원 밖이어도 원을 가로지르는 앞 선분에서 먼저 멈춘다 ----
def test_the_stop_is_the_first_entry_even_through_an_earlier_segment():
    from fleet_core.traffic.zone.cleaning import first_within
    pts = [(-0.1, 0.0), (0.1, 0.0), (0.0, 0.2), (0.0, 0.0)]
    p = first_within(pts, (0.0, 0.0), 0.05)
    assert math.dist(p, (-0.05, 0.0)) < 1e-9
    assert first_within([(0.0, 0.01), (1.0, 0.0)], (0.0, 0.0), 0.05) == (0.0, 0.01)
    p = first_within([(1.0, 0.0), (1.0, 0.0), (0.0, 0.0)], (0.0, 0.0), 0.05)  # 길이 0 선분
    assert math.dist(p, (0.05, 0.0)) < 1e-9
