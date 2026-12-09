"""ahead_footprint: 앞길 정지를 몸 모양(넓힌 발자국 안의 LETHAL 칸)으로 본다. ROS 없이 돈다.

경로 중심 칸은 비용이 낮아도 몸 옆면에 걸리는 물체에 선다(Gazebo 상자 옆면 접촉)."""
import math

import pytest

from pode_fsm.core import BLOCKED, MOVING, CancelNav, FsmParams, LimitSpeed, PodeFsm, SendPath
from pode_fsm.costmap import CostmapQuery, Grid, from_frame, lethal_in, lethal_in_frame, obstacle_on, to_frame

DRIVING = (0.12, 0.0)
STILL = (0.0, 0.0)
START = (0.20, 0.30, 0.0)
TARGET = (1.00, 0.30, 0.0)
RES = 0.025
W, H = 80, 50


def seen(cells):
    """{(x, y): 비용} 칸을 가진 0.025 m 격자. 칸 중심은 0.025 m 배수 자리."""
    data = [0] * (W * H)
    for (x, y), cost in cells.items():
        data[round(y / RES) * W + round(x / RES)] = cost
    grid = Grid(RES, -RES / 2, -RES / 2, 0.0, W, H, data)
    return CostmapQuery(lambda pts: obstacle_on(grid, pts),
                        lambda shapes, margin, centres=None: lethal_in(grid, shapes, margin, centres=centres))


CLEAR = seen({})
# 경로(y 0.30) 옆 0.05 m에 상자 칸, 중심 쪽 칸은 팽창 비용만
SIDE_BOX = seen({(0.60, 0.35): 100, (0.60, 0.325): 94})


def wall(y):
    return seen({(RES * k, y): 100 for k in range(65)})


def tick(fsm, t, x, obstacle=CLEAR, speed=DRIVING):
    fsm.heartbeat(t)
    return [c for c in fsm.tick(t, (x, 0.30, 0.0), speed, obstacle) if not isinstance(c, LimitSpeed)]


def started(route=(START[:2], TARGET[:2]), target=TARGET, **kw):
    fsm = PodeFsm(FsmParams(**{"ahead_stop": True, **kw}), robot_id="pode3")
    fsm.tick(0.0, START, STILL, CLEAR)
    cmds = fsm.move("g1", 0.0, "clean_line_6", target, list(route), START)
    [send] = [c for c in cmds if isinstance(c, SendPath)]
    return fsm, send


def stops(cmds):
    return any(isinstance(c, CancelNav) for c in cmds)


def test_off_by_default_the_centre_check_misses_the_box_beside():
    fsm, _ = started()
    assert FsmParams().ahead_footprint is False
    for k, x in enumerate((0.40, 0.46, 0.52, 0.58)):
        assert not stops(tick(fsm, 0.1 * (k + 1), x, SIDE_BOX))
    assert fsm.state() == MOVING


def test_body_check_stops_for_a_lethal_cell_beside_the_path():
    fsm, _ = started(ahead_footprint=True)
    assert not stops(tick(fsm, 0.1, 0.30, SIDE_BOX))  # 상자까지 멀다
    assert [type(c) for c in tick(fsm, 0.2, 0.46, SIDE_BOX)] == [CancelNav]
    assert fsm.state() == BLOCKED
    # 알리는 점은 경로 위 점이 아니라 걸린 LETHAL 칸 중심(관제가 상자 자리로 쓴다)
    assert fsm.ahead_point() == pytest.approx((0.60, 0.35))


def test_a_wall_farther_than_the_margin_does_not_stop():
    fsm, _ = started(ahead_footprint=True)
    for k, x in enumerate((0.30, 0.50, 0.70, 0.90)):
        assert not stops(tick(fsm, 0.1 * (k + 1), x, wall(0.375)))  # 중심선에서 0.075 m
        assert not stops(tick(fsm, 0.1 * (k + 1) + 0.05, x, wall(0.225)))
    assert fsm.state() == MOVING


def test_margin_widens_the_body():
    fsm, _ = started(ahead_footprint=True, ahead_margin_m=0.02)  # 반폭 0.056 + 0.02 > 0.075
    assert [type(c) for c in tick(fsm, 0.1, 0.30, wall(0.375))] == [CancelNav]


def test_clears_by_the_body_check_and_resends_after_the_cell_goes():
    fsm, send = started(ahead_footprint=True)
    tick(fsm, 0.1, 0.46, SIDE_BOX)
    fsm.nav_result(send.seq, "canceled", 0.15, (0.46, 0.30, 0.0), CLEAR)
    tick(fsm, 0.3, 0.46, CLEAR, STILL)
    [again] = [c for c in tick(fsm, 1.4, 0.46, CLEAR, STILL) if isinstance(c, SendPath)]
    assert again.seq != send.seq and fsm.ahead_point() is None


def test_stays_stopped_while_the_cell_beside_remains():
    fsm, send = started(ahead_footprint=True)
    tick(fsm, 0.1, 0.46, SIDE_BOX)
    fsm.nav_result(send.seq, "canceled", 0.15, (0.46, 0.30, 0.0), SIDE_BOX)
    for k in range(1, 40):
        assert not [c for c in tick(fsm, 0.1 + 0.1 * k, 0.46, SIDE_BOX, STILL) if isinstance(c, SendPath)]
        assert fsm.state() == BLOCKED


CORNER = (START[:2], (0.50, 0.30), (0.50, 0.90))
NORTH = (0.50, 0.90, math.pi / 2)


def west_of_north_leg(x):
    return seen({(x, 0.40 + RES * k): 100 for k in range(21)})


def test_sample_heading_follows_the_path_round_a_corner():
    # 북쪽 다리 서쪽 0.075 m 벽: 몸이 북쪽을 보면 안 닿고, 동쪽을 본 채면 몸 뒤가 닿는다
    fsm, _ = started(CORNER, NORTH, ahead_footprint=True, ahead_stop_m=0.35)
    assert not stops(tick(fsm, 0.1, 0.38, west_of_north_leg(0.425)))
    # 0.05 m 옆 벽에는 선다
    assert [type(c) for c in tick(fsm, 0.2, 0.38, west_of_north_leg(0.45))] == [CancelNav]
    x, y = fsm.ahead_point()
    assert x == pytest.approx(0.45) and 0.40 <= y <= 0.90  # 벽 칸


def test_lethal_in_counts_cell_centres_inside_the_widened_shape():
    data = [0] * (W * H)
    data[round(0.35 / RES) * W + round(0.60 / RES)] = 100
    grid = Grid(RES, -RES / 2, -RES / 2, 0.0, W, H, data)
    square = [(0.55, 0.25), (0.65, 0.25), (0.65, 0.34), (0.55, 0.34)]
    assert lethal_in(grid, [square], 0.0) is None
    k, cell = lethal_in(grid, [square], 0.011)
    assert k == 0 and cell == pytest.approx((0.60, 0.35))
    far = [(0.0, 0.0), (0.1, 0.0), (0.1, 0.1)]
    assert lethal_in(grid, [far, square], 0.011)[0] == 1


def test_lethal_in_reports_the_hit_cell_nearest_the_shape_centre():
    data = [0] * (W * H)
    for x, y in ((0.60, 0.40), (0.60, 0.35), (0.65, 0.40)):
        data[round(y / RES) * W + round(x / RES)] = 100
    grid = Grid(RES, -RES / 2, -RES / 2, 0.0, W, H, data)
    body = [(0.50, 0.25), (0.70, 0.25), (0.70, 0.45), (0.50, 0.45)]  # 가운데 (0.60, 0.35)
    assert lethal_in(grid, [body], 0.0)[1] == pytest.approx((0.60, 0.35))


def test_lethal_in_point_is_in_the_shape_frame_on_a_turned_grid():
    # 격자 원점이 (1.0, 2.0)에서 90도 돈 격자: 격자 칸 (i, j) 중심의 바깥 좌표로 알린다
    yaw = math.pi / 2
    data = [0] * (W * H)
    data[4 * W + 6] = 100  # 격자 안 (6.5, 4.5) 칸
    grid = Grid(RES, 1.0, 2.0, yaw, W, H, data)
    gx, gy = 6.5 * RES, 4.5 * RES
    want = (1.0 - gy, 2.0 + gx)
    box = [(want[0] - 0.02, want[1] - 0.02), (want[0] + 0.02, want[1] - 0.02),
           (want[0] + 0.02, want[1] + 0.02), (want[0] - 0.02, want[1] + 0.02)]
    k, cell = lethal_in(grid, [box], 0.0)
    assert k == 0 and cell == pytest.approx(want)


def test_from_frame_undoes_to_frame():
    tf = (0.3, -0.2, 0.7)
    pts = [(1.0, 2.0), (-0.5, 0.25)]
    back = from_frame(to_frame(pts, tf), tf)
    assert [v for q in back for v in q] == pytest.approx([v for q in pts for v in q])


def test_lethal_in_measures_nearness_from_the_given_centre_not_the_vertex_mean():
    # 뒤가 긴 몸: 꼭짓점 평균은 (0.55, 0.35), 로봇 중심은 (0.60, 0.35)
    data = [0] * (W * H)
    for x in (0.525, 0.65):
        data[round(0.35 / RES) * W + round(x / RES)] = 100
    grid = Grid(RES, -RES / 2, -RES / 2, 0.0, W, H, data)
    body = [(0.66, 0.30), (0.66, 0.40), (0.44, 0.40), (0.44, 0.30)]
    assert lethal_in(grid, [body], 0.0)[1] == pytest.approx((0.525, 0.35))
    assert lethal_in(grid, [body], 0.0, centres=[(0.60, 0.35)])[1] == pytest.approx((0.65, 0.35))


def test_the_body_check_reports_the_cell_nearest_the_robot_centre():
    # 발자국은 뒤가 길다(앞 0.040, 뒤 0.076): 몸 앞 칸과 몸 뒤 칸이 함께 걸리면 앞 칸이 로봇 중심에 가깝다
    fsm, _ = started(ahead_footprint=True, ahead_stop_m=0.0)
    cells = seen({(0.475, 0.35): 100, (0.375, 0.35): 100})  # 로봇 x 0.44: 앞 0.035, 뒤 0.065
    assert stops(tick(fsm, 0.1, 0.44, cells))
    assert fsm.ahead_point() == pytest.approx((0.475, 0.35))


def test_lethal_in_frame_picks_by_robot_centre_and_answers_in_the_map_frame():
    # costmap은 odom 프레임(로컬 costmap), 지도 -> odom 변환은 이동 + 회전
    tf = (0.5, -0.3, 0.6)
    front, rear, centre = (0.65, 0.35), (0.525, 0.35), (0.60, 0.35)
    data = [0] * (160 * 160)
    grid = Grid(RES, -1.0, -1.0, 0.0, 160, 160, data)
    for x, y in to_frame([front, rear], tf):
        data[math.floor((y + 1.0) / RES) * 160 + math.floor((x + 1.0) / RES)] = 100
    body = [(0.67, 0.30), (0.67, 0.40), (0.44, 0.40), (0.44, 0.30)]  # 뒤가 긴 몸(꼭짓점 평균 x 0.555)
    k, cell = lethal_in_frame(grid, [body], 0.02, [centre], tf)
    assert k == 0 and math.dist(cell, front) <= RES
    _, cell = lethal_in_frame(grid, [body], 0.02, None, tf)
    assert math.dist(cell, rear) <= RES
    assert lethal_in_frame(grid, [body], 0.02, [centre], None) is None  # 같은 프레임으로 보면 칸이 다른 자리
