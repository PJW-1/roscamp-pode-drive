"""fwd_metrics.py 시험(ROS 없이 돈다). 멈춤 구간 시험은 noshim test_reverse_time_weighted.py와 같은 값이다."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fwd_metrics as fm  # noqa: E402


def test_stop_span_needs_10s_within_5cm():
    still = [[t * 0.5, 0.0, 0.01 * (t % 2), 0.0] for t in range(25)]
    moving = [[12.5 + t * 0.5, 0.1 * (t + 1), 0.0, 0.0] for t in range(4)]
    assert fm.truth_stop_spans(still + moving) == [(0.0, 12.0)]


def test_short_stop_is_not_a_span():
    pts = [[t * 0.5, 0.0, 0.0, 0.0] for t in range(19)] + [[9.5, 0.2, 0.0, 0.0]]
    assert fm.truth_stop_spans(pts) == []


def test_overlapping_stops_are_merged():
    pts = [[float(t), 0.0, 0.0, 0.0] for t in range(0, 11)]
    pts += [[float(t), 0.049, 0.0, 0.0] for t in range(11, 20)]
    pts += [[float(t), 0.098, 0.0, 0.0] for t in range(20, 29)]
    assert fm.truth_stop_spans(pts) == [(0.0, 28.0)]


def _moving_truth(t1):
    return [[t * 0.1, 0.01 * t, 0.0, 0.0] for t in range(int(t1 * 10) + 1)]


def test_time_weighted_fraction_with_hold_cap_and_threshold():
    # 0.1 s 간격 명령 10개: 앞 4개 후진(−0.05), 하나는 문턱 안(−0.004), 나머지 앞으로
    vs = [-0.05] * 4 + [-0.004] + [0.1] * 5
    rec = {"t_start": 0.0, "t_end": 1.0, "truth": _moving_truth(1.0),
           "cmd": [[i * 0.1, v, 0.0] for i, v in enumerate(vs)]}
    r = fm.leg_reverse(rec)
    assert r["rev_n"] == 4 and r["cmd_n"] == 10
    assert abs(r["w"] - 1.0) < 1e-9 and abs(r["w_rev"] - 0.4) < 1e-9
    assert abs(r["w_rev_move"] / r["w_move"] - 0.4) < 1e-9
    # 명령 사이가 0.2 s보다 길면 0.2 s만 센다
    rec2 = {**rec, "cmd": [[0.0, -0.05, 0.0], [0.5, 0.1, 0.0]]}
    r2 = fm.leg_reverse(rec2)
    assert abs(r2["w_rev"] - 0.2) < 1e-9 and abs(r2["w"] - 0.4) < 1e-9


def test_reverse_inside_a_10s_stop_is_left_out_of_the_moving_fraction():
    truth = [[t * 0.5, 0.0, 0.0, 0.0] for t in range(25)]  # 0~12 s 멈춤
    truth += [[12.5 + t * 0.5, 0.1 * (t + 1), 0.0, 0.0] for t in range(8)]  # 12.5~16 s 움직임
    cmd = [[t * 0.1, -0.05, 0.0] for t in range(120)] + [[12.0 + t * 0.1, 0.1, 0.0] for t in range(40)]
    r = fm.leg_reverse({"t_start": 0.0, "t_end": 16.0, "truth": truth, "cmd": cmd})
    assert r["stop_s"] == 12.0
    assert r["w_rev_move"] < 1e-9 and r["w_move"] > 3.9
    assert r["w_rev"] / r["w"] > 0.7


def test_no_commands_is_unknown_not_zero():
    r = fm.leg_reverse({"t_start": 0.0, "t_end": 1.0, "truth": _moving_truth(1.0), "cmd": []})
    assert r["rev_n"] is None and r["w_move"] is None
    assert fm.pooled([r])["move_frac"] is None


def test_pooled_divides_after_summing_legs():
    a = {"rev_n": 1, "cmd_n": 10, "w": 1.0, "w_rev": 0.1, "w_move": 1.0, "w_rev_move": 0.1, "stop_s": 0.0}
    b = {"rev_n": 9, "cmd_n": 10, "w": 3.0, "w_rev": 0.9, "w_move": 3.0, "w_rev_move": 0.9, "stop_s": 0.0}
    p = fm.pooled([a, b])
    assert abs(p["move_frac"] - 0.25) < 1e-9 and p["rev_n"] == 10 and p["cmd_n"] == 20
