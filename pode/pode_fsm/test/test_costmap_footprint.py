"""실제 발자국으로 막힘 판정(block_footprint, 기본 끔). ROS 없이 돈다.

설계: docs/design_obstacle_footprint_2026-12-04.md.
켜면 지금 판정(중심선 점이 99 이상) OR 발자국 판정이다.
"""
import math
import random
from itertools import pairwise
from pathlib import Path

import pytest
from pode_fsm.costmap import (
    PATH_STEP_M,
    PODE_FOOTPRINT,
    TURN_STEP_RAD,
    Grid,
    blocked_on,
    convex_hull,
    footprint_hits,
    footprint_poses,
    obstacle_on,
    poses_along,
    use_footprint,
)

RES = 0.025


def grid(cells=None, size=40, res=RES):
    data = [0] * (size * size)
    for (i, j), v in (cells or {}).items():
        data[j * size + i] = v
    return Grid(resolution=res, origin_x=0.0, origin_y=0.0, origin_yaw=0.0,
                width=size, height=size, data=data)


def inflated(lethal, size=40):
    """Nav2처럼: 치명 칸 100, 칸 거리 1.6칸(내접 0.040 m) 안은 99, 그 밖 3칸 안은 50."""
    cells = {}
    for i in range(size):
        for j in range(size):
            d = min(math.hypot(i - a, j - b) for a, b in lethal)
            cells[(i, j)] = 100 if d == 0 else 99 if d <= 0.040 / RES else 50 if d <= 3 else 0
    return grid(cells, size)


def line(y, x0=0.10, x1=0.60, step=0.02):
    n = round((x1 - x0) / step)
    return [(x0 + k * step, y) for k in range(n + 1)]


def center(i, j, res=RES):
    return ((i + 0.5) * res, (j + 0.5) * res)


def test_a_cell_beside_the_body_is_missed_by_the_centre_line_but_hit_by_the_footprint():
    # 치명 칸 중심이 경로에서 옆으로 0.05 m: 반폭 0.056 m 안이고 내접 띠(1.6칸) 밖이다
    g = inflated([(16, 10)])
    path = line(center(16, 10)[1] - 0.05)
    assert not blocked_on(g, path, footprint=False)
    assert blocked_on(g, path, footprint=True)


def test_the_cell_square_counts_not_only_its_centre():
    # 칸 중심은 옆 0.065 m(반폭 밖)지만 칸 가장자리는 0.0525 m(반폭 안)다
    g = inflated([(16, 10)])
    path = line(center(16, 10)[1] - 0.065)
    assert blocked_on(g, path, footprint=True)


def test_a_cell_well_beside_the_body_is_clear_both_ways():
    # 칸 가장자리가 옆 0.0625 m: 반폭 0.056 m 밖
    g = inflated([(16, 10)])
    path = line(center(16, 10)[1] - 0.075)
    assert not blocked_on(g, path, footprint=False)
    assert not blocked_on(g, path, footprint=True)


def test_the_margin_widens_the_footprint():
    g = inflated([(16, 10)])
    path = line(center(16, 10)[1] - 0.075)
    assert blocked_on(g, path, footprint=True, margin=0.01)


def test_a_cell_on_the_path_is_blocked_both_ways():
    g = inflated([(16, 10)])
    path = line(center(16, 10)[1])
    assert blocked_on(g, path, footprint=False)
    assert blocked_on(g, path, footprint=True)


def test_on_keeps_every_old_block_even_when_the_body_misses_it():
    # 99 칸만 있으면 발자국은 닿지 않지만 켜도 지금 판정을 그대로 더한다(합집합)
    g = grid({(16, 10): 99, (17, 10): 98})
    path = line(center(16, 10)[1])
    assert not footprint_hits(g, poses_along(path))
    assert blocked_on(g, path, footprint=False)
    assert blocked_on(g, path, footprint=True)


def test_on_is_never_clearer_than_off_on_random_grids():
    rnd = random.Random(7)
    for _ in range(200):
        cells = {(rnd.randrange(40), rnd.randrange(40)): rnd.choice([100, 99, 98, 50, -1])
                 for _ in range(rnd.randrange(30))}
        g = grid(cells)
        pts = [(rnd.uniform(-0.1, 1.1), rnd.uniform(-0.1, 1.1)) for _ in range(rnd.randrange(30))]
        pose = (rnd.uniform(0, 1), rnd.uniform(0, 1), rnd.uniform(-3, 3))
        if blocked_on(g, pts, footprint=False):
            assert blocked_on(g, pts, footprint=True, pose=pose, end_yaw=0.5)


def test_unknown_cells_do_not_block_the_footprint():
    g = grid({(16, 10): -1})
    assert not blocked_on(g, line(center(16, 10)[1]), footprint=True)


def test_a_cell_beyond_the_last_pose_is_not_blocking():
    # 칸 가장자리가 마지막 자세 앞 모서리(x 0.040)보다 0.02 m 더 앞
    g = inflated([(28, 10)])
    cx, cy = center(28, 10)
    assert not blocked_on(g, line(cy, x1=cx - 0.07), footprint=True)
    assert blocked_on(g, line(cy, x1=cx - 0.03), footprint=True)


def test_poses_face_the_next_point_and_repeated_points_keep_the_heading():
    poses = poses_along([(0.0, 0.0), (0.0, 0.1), (0.1, 0.1), (0.1, 0.1)])
    assert [p[2] for p in poses] == [pytest.approx(math.pi / 2), pytest.approx(0.0),
                                     pytest.approx(0.0), pytest.approx(0.0)]
    # 모두 같은 점(경로 끝에 선 로봇)이면 주어진 처음 방향(지금 자세의 방향)을 쓴다
    assert poses_along([(0.3, 0.4), (0.3, 0.4)], yaw=1.0) == [(0.3, 0.4, 1.0), (0.3, 0.4, 1.0)]
    assert poses_along([]) == []


def test_the_footprint_poses_add_the_current_pose_and_the_turns_in_place():
    path = [(0.0, 0.0), (0.1, 0.0)]
    poses = footprint_poses(path, pose=(0.0, 0.0, math.pi / 2), end_yaw=-math.pi / 2)
    assert poses[0][:3] == (0.0, 0.0, math.pi / 2)
    # 지금 방향 90도 → 경로 방향 0도: TURN_STEP_RAD 이하 간격으로 돈다
    start = [p[2] for p in poses if p[0] == 0.0]
    assert all(abs(a - b) <= TURN_STEP_RAD + 1e-9 for a, b in pairwise(start))
    assert start[-1] == pytest.approx(0.0)
    # 끝에서 0도 → 목표 방향 −90도
    end = [p[2] for p in poses if p[0] == pytest.approx(0.1)]
    assert end[0] == pytest.approx(0.0) and end[-1] == pytest.approx(-math.pi / 2)
    assert all(abs(a - b) <= TURN_STEP_RAD + 1e-9 for a, b in pairwise(end))
    # 자세 없이 부르면 경로 자세만(곧은 0.1 m는 0.04 m 이하 간격으로 나눈다)
    only = footprint_poses(path)
    assert only[0] == poses_along(path)[0] and only[-1] == pytest.approx(poses_along(path)[-1])
    assert all(p[0] == pytest.approx(x) for p, x in zip(only, (0.0, 0.1 / 3, 0.2 / 3, 0.1),
                                                     strict=True))


def test_path_poses_are_thinned_to_the_step_but_keep_both_ends():
    path = line(0.0)  # 0.02 m 간격 26점
    kept = footprint_poses(path)
    assert kept[0] == poses_along(path)[0] and kept[-1] == poses_along(path)[-1]
    assert all(math.dist(a[:2], b[:2]) <= PATH_STEP_M + 1e-9 for a, b in pairwise(kept))
    assert len(kept) < len(path)


def _dense(seq, step_m=0.002, step_rad=0.01):
    # 자세 사이를 곧게(위치 직선, 방향 짧은 쪽) 잘게 이은 자세들:
    # 판정이 덮어야 할 실제 움직임의 표본
    out = [seq[0][:3]]
    for a, b in pairwise(seq):
        d = math.remainder(b[2] - a[2], math.tau)
        n = max(1, math.ceil(math.dist(a[:2], b[:2]) / step_m), math.ceil(abs(d) / step_rad))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, a[2] + d * k / n)
                for k in range(1, n + 1)]
    return out


def _motion(points, pose, end_yaw):
    # 판정이 가정하는 움직임: 지금 자세 → 제자리에서 경로 방향 → 경로 자세들 → 끝에서 목표 방향
    path = poses_along(points, pose[2])
    seq = [tuple(pose), (pose[0], pose[1], path[0][2]), *path]
    if end_yaw is not None:
        seq.append((path[-1][0], path[-1][1], end_yaw))
    return seq


def test_the_sampled_poses_never_miss_a_cell_the_continuous_motion_touches():
    # 제자리 회전(뒤 모서리가 쓰는 얇은 영역)과 굽은 경로(짧게 꺾였다 돌아오는 구간 포함)에서
    # 잘게 이은 움직임이 닿는 칸이면 판정도 반드시 참이어야 한다
    # 씨앗 25: 되짚는 점을 빼던 옛 솎기를 잡는 씨앗(23은 못 잡았다)
    rnd = random.Random(25)
    checked = 0
    for _ in range(1000):
        cx, cy = rnd.uniform(0.4, 0.6), rnd.uniform(0.4, 0.6)
        # 곧은 경로(굽음 0)도 섞는다: 축 방향으로 되짚는 점은 곧은 경로에서만 솎기 대상이 된다
        heading = rnd.uniform(-math.pi, math.pi)
        curve = rnd.choice([0.0, rnd.uniform(-25.0, 25.0)])
        pts, (x, y) = [], (cx, cy)
        for _k in range(rnd.randrange(2, 20)):
            pts.append((x, y))
            heading += curve * 0.02 * rnd.uniform(0.0, 1.0)
            x, y = x + 0.02 * math.cos(heading), y + 0.02 * math.sin(heading)
        if len(pts) > 1 and rnd.random() < 0.4:
            # 뒤로 갔다 다시 앞으로 가는 경로(같은 점을 되짚는다)
            m = rnd.randrange(1, len(pts))
            back = pts[-1 - m:-1][::-1]
            pts += back + back[::-1][1:] + [pts[-1]]
        pose = (cx + rnd.uniform(-0.03, 0.03), cy + rnd.uniform(-0.03, 0.03),
                rnd.uniform(-math.pi, math.pi))
        if len(pts) > 1 and rnd.random() < 0.3:
            # 경로 위 둘째 점에 경로 방향으로 선 로봇(첫 점이 뒤쪽)
            pose = (*pts[1], math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0]))
        end_yaw = rnd.choice([None, rnd.uniform(-math.pi, math.pi)])
        cell = (math.floor((cx + rnd.uniform(-0.2, 0.2)) / RES),
                math.floor((cy + rnd.uniform(-0.2, 0.2)) / RES))
        g = grid({cell: 100})
        if footprint_hits(g, footprint_poses(pts, pose, end_yaw)):
            continue
        checked += 1
        assert not footprint_hits(g, _dense(_motion(pts, pose, end_yaw))), (pts, pose, end_yaw,
                                                                            cell)
    assert checked > 100


def test_a_point_where_the_path_turns_back_along_the_body_axis_is_kept():
    # 지금 자세 (0.02, 0.2, 0), 경로 (0, 0.2) → (0.02, 0.2) → (0.04, 0.2): 경로 첫 자세는 뒤로 갔다
    # 돌아오는 점이라 빼면 그 자세 뒤쪽 칸 x [-0.10, -0.075], y [0.20, 0.225]를 놓친다
    g = Grid(resolution=RES, origin_x=-0.5, origin_y=-0.5, origin_yaw=0.0, width=40, height=40,
             data=[100 if k == 28 * 40 + 16 else 0 for k in range(1600)])
    path = [(0.0, 0.2), (0.02, 0.2), (0.04, 0.2)]
    assert footprint_hits(g, poses_along(path))  # 그 자세만으로도 닿는다
    assert blocked_on(g, path, True, pose=(0.02, 0.2, 0.0))


def test_points_farther_apart_than_the_step_are_filled_in():
    # 0.2 m 떨어진 두 점: 그 사이 옆 칸도 본다
    g = grid({(12, 8): 100})  # 칸 x 0.30~0.325, y 0.20~0.225
    assert footprint_hits(g, footprint_poses([(0.2, 0.16), (0.4, 0.16)]))


def test_a_cell_touching_the_low_edge_of_the_box_is_scanned():
    # 발자국 둘레의 최소 x가 칸 경계에 정확히 놓여도 그 경계에서 끝나는 칸을 본다(최대 쪽과 같게)
    square = ((-0.25, -0.25), (0.25, -0.25), (0.25, 0.25), (-0.25, 0.25))
    g = Grid(resolution=0.125, origin_x=0.0, origin_y=0.0, origin_yaw=0.0, width=10, height=10,
             data=[100 if k == 3 * 10 + 3 else 0 for k in range(100)])  # 칸 x 0.375~0.5
    assert footprint_hits(g, [(0.75, 0.5, 0.0)], footprint=square)  # 최소 x 0.5
    g2 = Grid(resolution=0.125, origin_x=0.0, origin_y=0.0, origin_yaw=0.0, width=10, height=10,
              data=[100 if k == 3 * 10 + 8 else 0 for k in range(100)])  # 칸 x 1.0~1.125
    assert footprint_hits(g2, [(0.75, 0.5, 0.0)], footprint=square)  # 최대 x 1.0


def test_a_footprint_without_area_is_refused():
    g = grid({(5, 5): 100})
    for bad in ((), ((0.1, 0.1),), ((0.0, 0.0), (0.1, 0.0)), ((0.0, 0.0), (0.1, 0.0), (0.2, 0.0))):
        with pytest.raises(ValueError):
            footprint_hits(g, [(0.1, 0.1, 0.0)], footprint=bad)


def test_a_cell_beside_the_body_between_two_kept_poses_is_still_seen():
    # 남긴 자세 사이(경로 x 0.12와 0.16 사이)의 옆 칸: 옆 끝 몸 길이 0.058 m > 간격 0.04 m
    g = grid({(5, 7): 100})  # 칸 x 0.125~0.15, y 0.175~0.20
    path = [(0.10 + k * 0.02, 0.175 - 0.05) for k in range(26)]
    assert footprint_hits(g, footprint_poses(path))


def test_the_rear_corner_swept_by_a_turn_in_place_is_seen():
    # 동쪽을 보는 로봇이 북쪽 경로로 제자리에서 돈다.
    # 뒤 오른쪽 모서리(반지름 0.0845 m)만 지나는 자리에 칸을 둔다.
    res, size = 0.005, 120
    rx, ry = 0.30, 0.30
    a = math.radians(225.0)
    ci = math.floor((rx + 0.081 * math.cos(a)) / res)
    cj = math.floor((ry + 0.081 * math.sin(a)) / res)
    g = grid({(ci, cj): 100}, size=size, res=res)
    path = [(rx, ry + k * 0.02) for k in range(20)]
    pose = (rx, ry, 0.0)
    # 처음 자세와 경로 자세에는 닿지 않는다
    assert not footprint_hits(g, [pose])
    assert not footprint_hits(g, poses_along(path, yaw=0.0))
    assert footprint_hits(g, footprint_poses(path, pose=pose))
    assert blocked_on(g, path, footprint=True, pose=pose)


def test_the_body_turns_with_the_path():
    # 북쪽으로 가는 경로: 동쪽 0.05 m의 칸은 몸 옆(반폭 0.056 m)이라 닿는다
    g = inflated([(20, 20)])
    cx, cy = center(20, 20)
    north = [(cx - 0.05, cy - 0.20 + k * 0.02) for k in range(21)]
    assert footprint_hits(g, poses_along(north))
    # 경로가 그 칸에서 북쪽 0.10 m부터 시작하면 칸은 몸 뒤(뒤 끝 0.076 m) 밖이다
    behind = [(cx, cy + 0.10 + k * 0.02) for k in range(10)]
    assert not footprint_hits(g, poses_along(behind))


def test_the_grid_rotation_is_respected():
    # 격자가 90도 돌아 있어도 같은 세계 자리의 칸을 찾는다
    g = Grid(resolution=RES, origin_x=1.0, origin_y=0.0, origin_yaw=math.pi / 2, width=40,
             height=40, data=[100 if k == 10 * 40 + 16 else 0 for k in range(1600)])
    # 격자 칸 (i 16, j 10)의 중심을 세계로: x = 1 - gy, y = gx
    wx, wy = 1.0 - 10.5 * RES, 16.5 * RES
    assert footprint_hits(g, poses_along([(wx - 0.2 + k * 0.02, wy - 0.05) for k in range(21)]))
    assert not footprint_hits(g, poses_along([(wx - 0.2 + k * 0.02, wy - 0.08)
                                             for k in range(21)]))


def test_off_is_exactly_the_old_check_on_random_grids():
    rnd = random.Random(4)
    for _ in range(200):
        cells = {(rnd.randrange(40), rnd.randrange(40)): rnd.choice([100, 99, 98, 50, -1])
                 for _ in range(rnd.randrange(30))}
        g = grid(cells)
        pts = [(rnd.uniform(-0.1, 1.1), rnd.uniform(-0.1, 1.1)) for _ in range(rnd.randrange(30))]
        pose = (rnd.uniform(0, 1), rnd.uniform(0, 1), rnd.uniform(-3, 3))
        assert blocked_on(g, pts, footprint=False, pose=pose, end_yaw=1.0) == obstacle_on(g, pts)


def test_no_points_never_block():
    g = grid({(0, 0): 100})
    assert not blocked_on(g, [], footprint=True, pose=(0.0, 0.0, 0.0))


def test_a_stale_grid_falls_back_to_the_old_check():
    # local costmap은 2 Hz로 온다.
    # 2 s(obstacle_report.MAX_AGE_S)보다 오래된 격자로는 발자국 판정을 하지 않는다
    assert use_footprint(True, 0.4) and use_footprint(True, 2.0)
    assert not use_footprint(True, 2.01)
    assert not use_footprint(False, 0.0)


def test_the_flag_is_off_by_default_and_the_margin_cannot_be_negative():
    from pode_fsm.params import FsmParams
    p = FsmParams()
    assert (p.block_footprint, p.block_footprint_margin_m) == (False, 0.0)
    with pytest.raises(ValueError):
        FsmParams(block_footprint_margin_m=-0.01)


class _Param:
    def __init__(self, value):
        self.value = value


class _FakeNode:
    """declare_parameter · get_parameter만 있는 대역(rclpy 없이)."""

    def __init__(self, given=None):
        self.given, self.values = dict(given or {}), {}

    def declare_parameter(self, name, default):
        self.values[name] = self.given.get(name, default)

    def get_parameter(self, name):
        return _Param(self.values[name])


def test_the_ros_parameters_are_declared_off_and_read_through():
    from pode_fsm.params_ros import declare_fsm_params
    node = _FakeNode()
    p, _ = declare_fsm_params(node)
    assert node.values["block_footprint"] is False
    assert node.values["block_footprint_margin_m"] == 0.0
    assert (p.block_footprint, p.block_footprint_margin_m) == (False, 0.0)
    p, _ = declare_fsm_params(_FakeNode({"block_footprint": True,
                                         "block_footprint_margin_m": 0.01}))
    assert (p.block_footprint, p.block_footprint_margin_m) == (True, 0.01)


def test_the_fsm_gives_its_pose_and_the_end_heading_only_near_the_end():
    from pode_fsm.core import FsmParams, PodeFsm
    fsm = PodeFsm(FsmParams())
    here = (0.35, 1.55, math.pi / 2)
    fsm.tick(0.0, here, (0.0, 0.0), lambda _p: False)
    assert fsm.footprint_view() == (here, None)
    fsm.move("g1", 0.0, "P-4", (0.35, 1.95, 0.3), [(0.35, 1.55), (0.35, 1.95)], here)
    assert fsm.footprint_view() == (here, pytest.approx(0.3))  # 0.4 m 남음 ≤ 0.5 m
    fsm.move("g2", 0.1, "P-5", (0.35, 2.55, 0.3), [(0.35, 1.55), (0.35, 2.55)], here)
    assert fsm.footprint_view() == (here, None)  # 1.0 m 남음


def test_the_end_heading_follows_the_sent_line_the_check_points_come_from():
    # 검사점은 보낸 선(g.sent)에서 뽑으므로 끝 회전도 그 선의 끝에 닿을 때만 본다
    from pode_fsm.core import FsmParams, PodeFsm
    from pode_fsm.geometry import Polyline
    from pode_fsm.records import Move
    fsm = PodeFsm(FsmParams())
    here = (0.0, 0.0, 0.0)
    fsm.tick(0.0, here, (0.0, 0.0), lambda _p: False)
    # 관제 경로는 0.4 m(남은 길 ≤ 0.5)지만 보낸 선은 0.8 m: 검사점이 끝에 닿지 않는다
    fsm._active = Move("g", "T", (0.4, 0.0, 1.0), Polyline([(0.0, 0.0), (0.4, 0.0)]),
                       sent=Polyline([(0.0, 0.0), (0.4, 0.0), (0.4, 0.4)]))
    assert fsm.footprint_view() == (here, None)
    # 관제 경로는 1.0 m지만 보낸 선은 0.3 m: 검사점이 끝에 닿는다
    fsm._active = Move("g", "T", (0.3, 0.0, 1.0), Polyline([(0.0, 0.0), (1.0, 0.0)]),
                       sent=Polyline([(0.0, 0.0), (0.3, 0.0)]))
    assert fsm.footprint_view() == (here, pytest.approx(1.0))


def _inside_hull(px, py, pose, hull):
    x, y, yaw = pose
    u = math.cos(yaw) * (px - x) + math.sin(yaw) * (py - y)
    v = -math.sin(yaw) * (px - x) + math.cos(yaw) * (py - y)
    return all((b[0] - a[0]) * (v - a[1]) - (b[1] - a[1]) * (u - a[0]) >= 0.0
               for a, b in zip(hull, [*hull[1:], hull[0]], strict=True))


def test_the_separating_axis_check_never_misses_a_sampled_overlap():
    # 칸 사각형 안 21 x 21 점 가운데 하나라도 껍질 안이면 겹침. 그때 판정은 반드시 참이어야 한다
    rnd = random.Random(11)
    hull = convex_hull(PODE_FOOTPRINT)
    g = grid({(20, 20): 100})
    x0, y0 = 20 * RES, 20 * RES
    samples = [(x0 + a * RES / 20, y0 + b * RES / 20) for a in range(21) for b in range(21)]
    hits = 0
    for _ in range(3000):
        pose = (x0 + rnd.uniform(-0.12, 0.14), y0 + rnd.uniform(-0.12, 0.14),
                rnd.uniform(-math.pi, math.pi))
        sampled = any(_inside_hull(px, py, pose, hull) for px, py in samples)
        if sampled:
            hits += 1
            assert footprint_hits(g, [pose]), pose
    assert hits > 300


def test_the_hull_covers_the_footprint_and_adds_at_most_2_mm():
    hull = convex_hull(PODE_FOOTPRINT)
    assert set(hull) <= set(PODE_FOOTPRINT)
    assert len(hull) == len(PODE_FOOTPRINT) - 4  # 오목한 꼭짓점 넷이 빠진다
    # 빠진 꼭짓점은 껍질 변에서 2 mm 안이다
    for p in set(PODE_FOOTPRINT) - set(hull):
        gaps = []
        for a, b in zip(hull, [*hull[1:], hull[0]], strict=True):
            dx, dy = b[0] - a[0], b[1] - a[1]
            gaps.append(abs(dx * (p[1] - a[1]) - dy * (p[0] - a[0])) / math.hypot(dx, dy))
        assert min(gaps) < 0.002


def test_the_footprint_matches_the_local_costmap_in_pode_nav_config():
    yaml = pytest.importorskip("yaml")
    params = (Path(__file__).resolve().parents[2] / "pode_nav_config" / "params"
              / "nav2_params.yaml")
    data = yaml.safe_load(params.read_text(encoding="utf-8"))
    ros = data["local_costmap"]["local_costmap"]["ros__parameters"]
    assert [tuple(p) for p in yaml.safe_load(ros["footprint"])] == list(PODE_FOOTPRINT)
    assert float(ros["footprint_padding"]) == 0.0
