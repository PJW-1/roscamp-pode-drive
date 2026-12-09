"""회전 안전 계산(sweep.py): 회전 영역, 옮길 자리, 회전 자리. 카트 · 진열대 모양은 시험 입력일 뿐 알고리즘에 없다."""
import math
import random
import time

import pytest

from pode_fsm.costmap import LETHAL, Grid
from pode_fsm.params import FOOTPRINT
from pode_fsm.sweep import (
    Reach,
    body_hit,
    disc_hit,
    find_spot,
    sweep_hit,
    turn_sites,
    turn_span,
)

RES = 0.025
REACH = Reach(FOOTPRINT)
# 12-09 stage1c 판의 카트(줄 6 위 (1.413, 0.638), 0.12 × 0.10)와 남쪽 진열대 윗면 y 0.404
CART = (1.353, 1.473, 0.588, 0.688)
SHELF = (1.264, 1.574, 0.364, 0.404)
# 접촉한 두 회전: boxq_5 줄 9 시작점 Nav2 다리, boxq_2 집 가는 다리(반시계로 크게 돌 때)
BOXQ5 = ((1.314, 0.523), -0.37, -2.31)
BOXQ2 = ((1.500, 0.518), 2.72, 4.5)


def raster(rects, ox=0.0, oy=0.0, size=(2.0, 1.0), yaw=0.0):
    """사각형 네 면을 라이다처럼 면 위 점이 든 칸만 LETHAL로 찍은 격자. 원점 (ox, oy)는 칸 정렬을 바꾼다."""
    w, h = int(size[0] / RES) + 2, int(size[1] / RES) + 2
    data = [0] * (w * h)
    grid = Grid(RES, ox - RES, oy - RES, yaw, w, h, data)
    for x0, x1, y0, y1 in rects:
        n = 80
        for k in range(n + 1):
            f = k / n
            for px, py in ((x0 + (x1 - x0) * f, y0), (x0 + (x1 - x0) * f, y1),
                           (x0, y0 + (y1 - y0) * f), (x1, y0 + (y1 - y0) * f)):
                gx, gy = grid.local(px, py)
                i, j = math.floor(gx / RES), math.floor(gy / RES)
                if 0 <= i < w and 0 <= j < h:
                    data[j * w + i] = LETHAL
    return grid


def exact_gap(rect, x, y, yaw_from, yaw_to):
    """사각형 면과 회전 영역 사이의 참 틈(m, 음수면 닿음). 칸 없이 면 위 점으로 잰다."""
    lo, hi = turn_span(yaw_from, yaw_to)
    x0, x1, y0, y1 = rect
    best = math.inf
    for k in range(201):
        f = k / 200
        for px, py in ((x0 + (x1 - x0) * f, y0), (x0 + (x1 - x0) * f, y1),
                       (x0, y0 + (y1 - y0) * f), (x1, y0 + (y1 - y0) * f)):
            r, th = math.hypot(px - x, py - y), math.atan2(py - y, px - x)
            best = min(best, r - REACH.max_over(th - hi, th - lo))
    return best


def test_reach_table_matches_the_footprint():
    assert REACH.rmax == pytest.approx(0.0845, abs=5e-4)  # 뒤 모서리
    assert REACH.max_over(0.0, 0.0) == pytest.approx(0.040, abs=2e-3)  # 앞 끝
    assert REACH.max_over(0.0, math.tau) == REACH.rmax
    assert REACH.max_over(math.pi - 0.05, math.pi + 0.05) == pytest.approx(0.076, abs=2e-3)


def test_turn_span_takes_the_short_way_and_widens_both_ends():
    lo, hi = turn_span(3.0, -3.0)  # +π 근처를 지나는 짧은 쪽
    assert hi - lo == pytest.approx(math.tau - 6.0)
    lo2, hi2 = turn_span(0.0, 1.0, 0.1)
    assert (lo2, hi2) == pytest.approx((-0.1, 1.1))


@pytest.mark.parametrize("case", [BOXQ5, BOXQ2], ids=["boxq_5", "boxq_2"])
def test_the_contact_turns_really_touch_and_are_always_caught(case):
    (x, y), a, b = case
    assert exact_gap(CART, x, y, a, b) < 0.0
    rng = random.Random(7)
    for _ in range(60):  # 칸 정렬을 바꿔도 놓치지 않는다
        grid = raster([CART, SHELF], rng.uniform(0, RES), rng.uniform(0, RES))
        hit = sweep_hit(grid, REACH, x, y, a, b, 0.0)
        assert hit is not None
        assert CART[0] - RES <= hit[0] <= CART[1] + RES and hit[1] >= CART[2] - RES


def test_a_free_turn_far_from_everything_is_free():
    grid = raster([CART, SHELF])
    assert sweep_hit(grid, REACH, 1.0, 0.6, 0.0, math.pi, 0.005) is None
    assert disc_hit(grid, REACH, 1.0, 0.6, 0.005) is None


def test_a_line_0113_from_a_shelf_turns_free_on_most_alignments():
    # 청소 줄은 진열대에서 0.113 m. 칸 모델이 보수적이라 칸 정렬에 따라 가끔 걸린다(재어 보니 100번 중 6번).
    # 1.2 cm 더 떨어지면 걸리지 않는다.
    rng = random.Random(3)
    hits = far = 0
    for _ in range(100):
        grid = raster([SHELF], rng.uniform(0, RES), rng.uniform(0, RES))
        hits += sweep_hit(grid, REACH, 1.4, 0.404 + 0.113, 0.0, math.pi, 0.005) is not None
        far += sweep_hit(grid, REACH, 1.4, 0.404 + 0.125, 0.0, math.pi, 0.005) is not None
    assert hits <= 10 and far == 0


def test_body_check_sees_the_sides_but_not_the_rear_reach():
    grid = raster([(0.9, 1.1, 0.40, 0.42)])
    # 몸 옆(0.056)에서 0.02 떨어진 벽(중심에서 0.076): 정지 몸은 비고, 한 바퀴 돌면 뒤 모서리(0.0845)가 닿는다
    assert body_hit(grid, REACH, 1.0, 0.40 - 0.056 - 0.02, 0.0, 0.0) is None
    assert disc_hit(grid, REACH, 1.0, 0.40 - 0.056 - 0.02, 0.0) is not None


def test_grid_yaw_is_handled():
    (x, y), a, b = BOXQ5
    grid = raster([CART, SHELF], yaw=0.3)
    assert sweep_hit(grid, REACH, x, y, a, b, 0.0) is not None
    assert sweep_hit(grid, REACH, 1.0, 0.6, 0.0, math.pi, 0.005) is None


def spot_for(grid, x, y, a, b, u, step=0.005, max_m=0.20, margin=0.005, turn=True):
    def free_turn(qx, qy):
        if not turn:
            return disc_hit(grid, REACH, qx, qy, margin) is None
        return sweep_hit(grid, REACH, qx, qy, a, b, margin, 0.15) is None

    def free_body(qx, qy, side):
        return body_hit(grid, REACH, qx, qy, a, margin + 0.005, centre=True, side=side) is None
    return find_spot(free_turn, free_body, x, y, u, step, max_m)


@pytest.mark.parametrize("case,limit,need", [(BOXQ5, 0.10, 40), (BOXQ2, 0.20, 36)],
                         ids=["boxq_5", "boxq_2"])
def test_spot_is_found_behind_on_the_way_the_robot_came(case, limit, need):
    """칸 정렬 40가지. boxq_5는 늘 0.10 안, boxq_2는 뒤로 가면 진열대 쪽으로 비스듬히 가까워져
    보수적 칸 모델로는 0.20 안에서 36번 넘게 찾는다(못 찾으면 서서 BLOCKED). 찾은 자리는 참 틈으로도 닿지 않는다."""
    (x, y), a, b = case
    rng = random.Random(11)
    found = 0
    for _ in range(40):
        grid = raster([CART, SHELF], rng.uniform(0, RES), rng.uniform(0, RES))
        spot = spot_for(grid, x, y, a, b, a)
        if spot is None:
            continue
        found += 1
        assert spot.d < 0.0 and abs(spot.d) <= limit
        assert exact_gap(CART, spot.x, spot.y, a, b) > 0.0
        assert exact_gap(SHELF, spot.x, spot.y, a, b) > 0.0
    assert found >= need


def test_nav_start_full_disc_spot_for_boxq_5():
    (x, y), a, _ = BOXQ5
    grid = raster([CART, SHELF])
    spot = spot_for(grid, x, y, a, a, a, turn=False)
    assert spot is not None and spot.d < 0.0
    assert exact_gap(CART, spot.x, spot.y, 0.0, math.pi) > 0.0
    assert exact_gap(CART, spot.x, spot.y, math.pi, math.tau - 1e-9) > 0.0


def test_spot_goes_forward_when_the_back_way_is_walled():
    # 바로 뒤 벽(몸 뒤 끝에서 1 cm): 돌면 뒤 모서리가 닿고, 뒤로는 더 가까워져 앞으로 찾는다
    grid = raster([(0.93, 0.94, 0.3, 0.7)])
    x, y, a, b = 1.035, 0.5, 0.0, math.pi / 2
    assert sweep_hit(grid, REACH, x, y, a, b, 0.005, 0.15) is not None
    assert body_hit(grid, REACH, x, y, a, 0.01, centre=True) is None
    spot = spot_for(grid, x, y, a, b, a)
    assert spot is not None and spot.d > 0.0
    assert sweep_hit(grid, REACH, spot.x, spot.y, a, b, 0.005, 0.15) is None


def test_no_spot_when_boxed_in():
    grid = raster([(0.90, 1.10, 0.43, 0.44), (0.90, 1.10, 0.56, 0.57)])  # 위아래 0.06 틈
    assert spot_for(grid, 1.0, 0.5, 0.0, math.pi / 2, 0.0) is None


def test_turn_sites_start_corner_end():
    pts = [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5)]
    sites = turn_sites(pts, robot_yaw=math.pi, final_yaw=0.0, lookahead=0.10, min_rad=0.70,
                       goal_rad=0.12)
    kinds = [s.kind for s in sites]
    assert kinds == ["start", "corner", "end"]
    start, corner, end = sites
    assert start.yaw_to == pytest.approx(0.0, abs=1e-6)
    assert 0.40 < corner.s < 0.5 and corner.u == pytest.approx(0.0)
    assert end.yaw_from == pytest.approx(math.pi / 2) and end.yaw_to == 0.0


def test_rounded_corner_is_not_a_site_and_free_heading_has_no_end():
    # 반지름 0.10 원호로 둥글린 90° 모서리, 앞보기 0.10: chord 각 약 0.5 rad
    arc = [(0.4 + 0.1 * math.sin(t / 20 * math.pi / 2), 0.1 - 0.1 * math.cos(t / 20 * math.pi / 2))
           for t in range(21)]
    pts = [(0.0, 0.0), *arc, (0.5, 0.6)]
    sites = turn_sites(pts, robot_yaw=0.0, final_yaw=None, lookahead=0.10, min_rad=0.70,
                       goal_rad=0.12)
    assert sites == []


def test_single_point_path_has_only_an_end_turn():
    sites = turn_sites([(1.0, 1.0)], robot_yaw=0.0, final_yaw=1.0, lookahead=0.10,
                       min_rad=0.70, goal_rad=0.12)
    assert [s.kind for s in sites] == ["end"]


def test_check_cost_is_small():
    grid = raster([CART, SHELF])
    (x, y), a, b = BOXQ5
    t0 = time.perf_counter()
    for _ in range(200):
        sweep_hit(grid, REACH, 1.0, 0.6, a, b, 0.005, 0.15)
    per_check = (time.perf_counter() - t0) / 200
    t0 = time.perf_counter()
    spot_for(grid, x, y, a, b, a)
    per_search = time.perf_counter() - t0
    print(f"per check {per_check * 1e3:.3f} ms, spot search {per_search * 1e3:.2f} ms")
    assert per_check < 0.005 and per_search < 0.2
