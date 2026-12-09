"""hesitation.py 시험: 넘긴 뒤 머뭇거림 시간 세기."""
import pytest

import hesitation as hz


def cmds(seq, dt=0.05, t=0.0):
    out = []
    for v, w in seq:
        out.append((round(t, 6), v, w))
        t += dt
    return out


def test_counts_low_speed_commands_right_after_a_rotation_piece_until_speed_returns():
    c = cmds([(0.1, 0.0)] * 2 + [(0.0, 0.5)] * 4 + [(0.005, 0.1)] * 6 + [(0.05, 0.0)] * 3)
    r = hz.leg_hesitation(c, 0.0, 10.0)
    assert r["rot_pieces"] == 1
    assert r["hes_s"] == pytest.approx(0.30)
    assert r["low_v_s"] == pytest.approx(0.30)


def test_no_hesitation_when_the_first_command_after_rotation_is_fast():
    c = cmds([(0.0, 0.5)] * 4 + [(0.05, 0.0)] * 3)
    assert hz.leg_hesitation(c, 0.0, 10.0)["hes_s"] == 0.0


def test_stops_at_the_next_rotation_piece_and_counts_each_piece():
    c = cmds([(0.0, 0.5)] * 2 + [(0.0, 0.0)] * 3 + [(0.0, -0.5)] * 2 + [(0.01, 0.0)] * 2 + [(0.1, 0.0)] * 2)
    r = hz.leg_hesitation(c, 0.0, 10.0)
    assert r["rot_pieces"] == 2
    assert r["hes_s"] == pytest.approx(0.15 + 0.10)


def test_low_speed_later_in_the_leg_is_only_in_low_v():
    c = cmds([(0.0, 0.5)] * 2 + [(0.1, 0.0)] * 2 + [(0.01, 0.0)] * 4 + [(0.1, 0.0)] * 2)
    r = hz.leg_hesitation(c, 0.0, 10.0)
    assert r["hes_s"] == 0.0
    assert r["low_v_s"] == pytest.approx(0.20)


def test_reverse_commands_count_as_moving():
    c = cmds([(0.0, 0.5)] * 2 + [(-0.05, 0.0)] * 3)
    assert hz.leg_hesitation(c, 0.0, 10.0)["hes_s"] == 0.0


def test_a_gap_in_commands_ends_the_count_and_the_last_command_adds_nothing():
    c = cmds([(0.0, 0.5)] * 2 + [(0.0, 0.0)] * 2) + [(5.0, 0.0, 0.0), (5.05, 0.0, 0.0)]
    r = hz.leg_hesitation(c, 0.0, 10.0)
    assert r["hes_s"] == pytest.approx(0.05)
    assert r["low_v_s"] == pytest.approx(0.10)


def test_only_commands_inside_the_window_count():
    c = cmds([(0.0, 0.5)] * 2 + [(0.0, 0.0)] * 10)
    r = hz.leg_hesitation(c, 0.0, 0.3)
    assert r["hes_s"] == pytest.approx(0.20)
    assert hz.leg_hesitation(c, 50.0, 60.0) is None


def test_summary_reports_unknown_legs_apart():
    s = hz.summarize([{"hes_s": 1.0, "low_v_s": 2.0}, {"hes_s": 3.0, "low_v_s": 2.0}, {"hes_s": None, "low_v_s": None}])
    assert s["legs"] == 3 and s["unknown"] == 1
    assert s["hes_s"]["mean"] == pytest.approx(2.0) and s["hes_s"]["max"] == 3.0


def test_a_gap_right_after_the_rotation_piece_counts_nothing():
    c = [(0.0, 0.0, 0.5), (1.0, 0.0, 0.0), (1.05, 0.0, 0.0), (1.10, 0.1, 0.0)]
    assert hz.leg_hesitation(c, 0.0, 10.0)["hes_s"] == 0.0


def test_the_window_end_cuts_a_command_in_the_middle():
    c = [(0.0, 0.0, 0.5), (0.05, 0.0, 0.0), (0.10, 0.0, 0.0), (0.15, 0.1, 0.0)]
    r = hz.leg_hesitation(c, 0.0, 0.12)
    assert r["hes_s"] == pytest.approx(0.07)
    assert r["low_v_s"] == pytest.approx(0.07)


def test_a_slow_command_held_into_the_window_counts_from_the_window_start():
    c = [(0.0, 0.1, 0.0), (0.05, 0.0, 0.0), (0.10, 0.0, 0.0), (0.15, 0.1, 0.0), (0.20, 0.1, 0.0)]
    r = hz.leg_hesitation(c, 0.08, 0.20)
    assert r["low_v_s"] == pytest.approx(0.07)
    assert r["hes_s"] == 0.0


def test_commands_with_the_same_time_do_not_end_the_count():
    c = [(0.0, 0.0, 0.5), (0.05, 0.0, 0.0), (0.05, 0.0, 0.0), (0.10, 0.1, 0.0)]
    assert hz.leg_hesitation(c, 0.0, 10.0)["hes_s"] == pytest.approx(0.05)


def test_a_window_inside_one_command_still_counts():
    c = [(0.0, 0.0, 0.0), (0.10, 0.0, 0.0), (0.20, 0.1, 0.0)]
    assert hz.leg_hesitation(c, 0.02, 0.08)["low_v_s"] == pytest.approx(0.06)


def test_hesitation_that_began_long_before_the_window_is_still_found():
    c = cmds([(0.0, 0.5)] * 2 + [(0.0, 0.0)] * 200 + [(0.1, 0.0)] * 2)
    r = hz.leg_hesitation(c, 8.0, 9.0)
    assert r["hes_s"] == pytest.approx(1.0)
    assert r["rot_pieces"] == 0


def test_a_rotation_piece_that_runs_past_the_window_end_is_counted():
    c = [(0.05, 0.0, 0.5), (0.10, 0.0, 0.5), (0.15, 0.0, 0.5), (0.20, 0.1, 0.0)]
    assert hz.leg_hesitation(c, 0.0, 0.12)["rot_pieces"] == 1


def test_a_window_inside_the_hold_of_the_last_rotation_command_counts_the_piece():
    c = [(0.0, 0.0, 0.5), (0.05, 0.0, 0.5), (0.10, 0.1, 0.0)]
    assert hz.leg_hesitation(c, 0.06, 0.08)["rot_pieces"] == 1
