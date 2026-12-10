"""lidar_near.press: 실물 pode2 측정(12-10)대로 0.09 m 안쪽 라이다 값만 눌러 읽는지 본다."""
import math

import numpy as np
import pytest

from fleet_gz_sim.lidar_near import NEAR_M, press


def one(r, range_min=0.0) -> float:
    return float(press([r], range_min)[0])


@pytest.mark.parametrize("true_m, read_m", [(0.066, 0.0848), (0.076, 0.0872), (0.086, 0.0889)])
def test_the_three_measured_points_read_as_the_real_lidar(true_m, read_m):
    assert one(true_m) == pytest.approx(read_m, abs=1e-6)


@pytest.mark.parametrize("r", [0.0, 0.03, 0.065])
def test_nearer_than_the_first_point_reads_the_first_value(r):
    assert one(r) == pytest.approx(0.0848, abs=1e-6)


def test_between_points_is_the_joined_line():
    assert one(0.071) == pytest.approx((0.0848 + 0.0872) / 2, abs=1e-6)
    # 0.086~0.090은 (0.086, 0.0889)와 (0.090, 0.090)을 잇는 선
    assert one(0.088) == pytest.approx((0.0889 + 0.090) / 2, abs=1e-6)


@pytest.mark.parametrize("r", [0.090, 0.0901, 0.2, 3.5, math.inf, -math.inf])
def test_far_and_infinite_values_stay(r):
    assert one(r) == np.float32(r)


def test_nan_stays():
    assert math.isnan(one(math.nan))


def test_values_under_range_min_stay():
    assert one(0.05, range_min=0.06) == np.float32(0.05)
    assert one(0.07, range_min=0.06) != np.float32(0.07)


def test_the_input_is_not_changed_and_length_stays():
    ranges = [0.07, 1.0, math.inf]
    out = press(ranges)
    assert ranges == [0.07, 1.0, math.inf] and len(out) == 3


def test_the_result_rises_with_the_true_distance():
    r = np.linspace(0.0, 0.2, 20001)
    out = press(r).astype(np.float64)
    assert np.all(np.diff(out) >= 0)


@pytest.mark.parametrize("edge", [0.066, 0.086, NEAR_M])
def test_no_jump_at_the_edges(edge):
    eps = 1e-6
    assert abs(one(edge + eps) - one(edge - eps)) < 1e-5
