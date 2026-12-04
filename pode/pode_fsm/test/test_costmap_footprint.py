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
    PODE_FOOTPRINT,
    Grid,
    blocked_on,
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
    assert poses[0] == (0.0, 0.0, math.pi / 2)
    yaws = [p[2] for p in poses]
    # 지금 방향 90도 → 경로 방향 0도: 0.1 rad 이하 간격으로 돈다
    start = [y for (x, _, y) in poses if x == 0.0]
    assert all(abs(a - b) <= 0.1 + 1e-9 for a, b in pairwise(start))
    assert start[-1] == pytest.approx(0.0)
    # 끝에서 0도 → 목표 방향 −90도
    end = [y for (x, _, y) in poses if x == pytest.approx(0.1)]
    assert end[0] == pytest.approx(0.0) and end[-1] == pytest.approx(-math.pi / 2)
    assert all(abs(a - b) <= 0.1 + 1e-9 for a, b in pairwise(end))
    assert len(yaws) == len(poses)
    # 자세 없이 부르면 경로 자세만
    assert footprint_poses(path) == poses_along(path)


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


def test_the_footprint_matches_the_local_costmap_in_pode_nav_config():
    yaml = pytest.importorskip("yaml")
    params = (Path(__file__).resolve().parents[2] / "pode_nav_config" / "params"
              / "nav2_params.yaml")
    data = yaml.safe_load(params.read_text(encoding="utf-8"))
    ros = data["local_costmap"]["local_costmap"]["ros__parameters"]
    assert [tuple(p) for p in yaml.safe_load(ros["footprint"])] == list(PODE_FOOTPRINT)
    assert float(ros["footprint_padding"]) == 0.0
