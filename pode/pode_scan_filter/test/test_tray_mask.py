"""tray_mask: 자기 몸(트레이 기둥) 점을 각도 창과 거리로 지우는 순수 함수."""
import math

import numpy as np
import pytest
from pode_scan_filter.tray_mask import drop_self_points, parse_windows

INC = math.radians(1.0)
AMIN = -math.pi


def _scan(r=0.1, n=360):
    return np.full(n, r)


def _angle(i):
    return AMIN + INC * i


def _dropped(out):
    return set(np.nonzero(np.isnan(out))[0].tolist())


def test_empty_windows_return_the_input_values_unchanged():
    r = np.array([0.1, math.inf, math.nan, 2.0])
    out = drop_self_points(r, AMIN, INC, [], 0.25)
    assert np.array_equal(out, r, equal_nan=True)


def test_a_beam_inside_the_window_and_closer_than_the_range_is_dropped():
    out = drop_self_points(_scan(), AMIN, INC, [(-40.0, -30.0)], 0.25)
    inside = {i for i in range(360) if -40.0 - 1e-6 <= math.degrees(_angle(i)) <= -30.0 + 1e-6}
    assert _dropped(out) == inside and len(inside) == 11


def test_a_beam_inside_the_window_but_farther_is_kept():
    out = drop_self_points(_scan(0.40), AMIN, INC, [(-40.0, -30.0)], 0.25)
    assert not _dropped(out)


def test_the_range_edge_is_exclusive():
    r = _scan(0.25)
    assert not _dropped(drop_self_points(r, AMIN, INC, [(-40.0, -30.0)], 0.25))
    r = _scan(0.2499)
    assert _dropped(drop_self_points(r, AMIN, INC, [(-40.0, -30.0)], 0.25))


def test_a_window_that_wraps_through_pi_covers_both_sides():
    out = drop_self_points(_scan(), AMIN, INC, [(170.0, -170.0)], 0.25)
    degs = {round(math.degrees(_angle(i))) for i in _dropped(out)}
    # 360 beams from -180 deg: there is no +180 beam
    assert degs == set(range(170, 180)) | set(range(-180, -169)) and len(degs) == 21


def test_a_non_wrapping_window_across_zero():
    out = drop_self_points(_scan(), AMIN, INC, [(-5.0, 5.0)], 0.25)
    assert {round(math.degrees(_angle(i))) for i in _dropped(out)} == set(range(-5, 6))


def test_several_windows_are_united():
    out = drop_self_points(_scan(), AMIN, INC, [(-39.0, -37.0), (31.0, 33.0)], 0.25)
    assert len(_dropped(out)) == 6


def test_beams_beyond_pi_in_angle_min_are_normalised():
    # angle_min 0, 360 beams: beam 190 is -170 deg
    out = drop_self_points(_scan(), 0.0, INC, [(-171.0, -169.0)], 0.25)
    assert _dropped(out) == {189, 190, 191}


def test_nan_and_inf_are_left_alone_and_do_not_warn(recwarn):
    r = np.array([math.nan, math.inf, -math.inf, 0.1])
    out = drop_self_points(r, math.radians(-2), INC, [(-10.0, 10.0)], 0.25)
    assert math.isinf(out[1]) and out[1] > 0 and math.isinf(out[2]) and out[2] < 0
    assert math.isnan(out[0]) and math.isnan(out[3])  # NaN stayed NaN; 0.1 dropped
    assert not recwarn.list


def test_the_input_array_is_not_modified():
    r = _scan()
    drop_self_points(r, AMIN, INC, [(-40.0, -30.0)], 0.25)
    assert not np.isnan(r).any()


def test_parse_windows():
    assert parse_windows("") == []
    assert parse_windows("-39,-26;31,40") == [(-39.0, -26.0), (31.0, 40.0)]
    assert parse_windows("170,-170;") == [(170.0, -170.0)]


@pytest.mark.parametrize("bad", ["1", "1,2,3", "a,b", "1,nan", "1,inf", "200,10", "1,2;x",
                                 "1..2,3", "181,20", "1e1,2", "+5,6", "5,", "-39,-26; 31,40",
                                 "1, 2", " 1,2", "1,2 ", "1\t,2", "1,2\n;0,18", "1,2\n;0,181"])
def test_parse_windows_refuses_bad_text(bad):
    with pytest.raises(ValueError):
        parse_windows(bad)


# ---- ±180도 경계: 같은 방향은 어느 쪽으로 적어도 맞는다 ----
def test_a_window_ending_at_plus_180_catches_the_beam_at_minus_180():
    out = drop_self_points(_scan(), AMIN, INC, [(170.0, 180.0)], 0.25)
    degs = {round(math.degrees(_angle(i))) for i in _dropped(out)}
    assert -180 in degs and 179 in degs and 170 in degs and len(degs) == 11


def test_a_window_starting_at_minus_180_catches_the_beam_at_plus_180():
    # angle_min -179: 마지막 빔이 +180
    out = drop_self_points(_scan(), math.radians(-179.0), INC, [(-180.0, -170.0)], 0.25)
    degs = {round(math.degrees(math.radians(-179.0) + INC * i)) for i in _dropped(out)}
    assert 180 in degs or -180 in degs
    assert len(_dropped(out)) == 11


def test_a_non_wrapping_window_matches_beams_given_as_plus_360():
    # angle_min 0: 빔 350..359도는 -10..-1도다
    out = drop_self_points(_scan(), 0.0, INC, [(-10.0, -1.0)], 0.25)
    assert _dropped(out) == set(range(350, 360))


def test_the_full_circle_window_drops_every_near_beam():
    out = drop_self_points(_scan(), AMIN, INC, [(-180.0, 180.0)], 0.25)
    assert len(_dropped(out)) == 360


def test_max_tray_range_is_bounded_at_15_cm():
    from pode_scan_filter.tray_mask import MAX_TRAY_RANGE_M
    assert MAX_TRAY_RANGE_M == 0.15
