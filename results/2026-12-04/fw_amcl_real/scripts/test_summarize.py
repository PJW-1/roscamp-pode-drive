"""summarize.py의 셈을 만든 자료로 본다(로봇 · bag 없이).  python3 -m pytest test_summarize.py"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import summarize as s  # noqa: E402

SQUARE = ((0.05, 0.05), (-0.05, 0.05), (-0.05, -0.05), (0.05, -0.05))
BOUNDS = (0.0, 0.0, 2.0, 1.0)


def test_protrusion_is_the_half_width_when_parallel_and_grows_when_turned():
    left = ((-0.1, 0.10), (0.1, 0.10))  # 왼쪽 벽, 몸과 나란히
    assert s.protrusion(*left, SQUARE) == pytest.approx(0.05)
    a = math.radians(10)
    turned = ((-0.1 * math.cos(a), 0.10 - 0.1 * math.sin(a)), (0.1 * math.cos(a), 0.10 + 0.1 * math.sin(a)))
    assert s.protrusion(*turned, SQUARE) > 0.05
    right = ((0.1, -0.10), (-0.1, -0.10))  # 오른쪽 벽, 직선 방향이 거꾸로여도 벽 쪽을 고른다
    assert s.protrusion(*right, SQUARE) == pytest.approx(0.05)


def test_estimate_chains_the_last_amcl_pose_with_the_odom_change_since():
    amcl = [(1.0, (1.0, 0.5, math.pi / 2))]
    odom = [(1.0, (5.0, 5.0, 0.0)), (2.0, (5.2, 5.0, 0.0))]  # odom 틀에서 0.2 m 앞으로
    x, y, yaw = s.estimate(amcl, odom, 2.0)
    assert (x, y, yaw) == pytest.approx((1.0, 0.7, math.pi / 2))
    assert s.estimate(amcl, odom, 0.5) is None
    # AMCL 자세 앞의 odom이 없으면 잇지 않는다(뒤의 odom으로 대신하지 않는다)
    assert s.estimate(amcl, [(1.5, (5.0, 5.0, 0.0)), (2.0, (5.2, 5.0, 0.0))], 2.0) is None


def _state(dist, seen=True, shift=0.0):
    return {"wall_seen": seen, "measured_dist": dist, "applied_shift": shift,
            "line_start": (-0.1, dist), "line_end": (0.1, dist)}


def test_edge_gaps_keep_only_edge_legs_near_a_wall_and_take_off_bias_and_body():
    # 남쪽 벽에서 0.1 m, 동쪽으로 달림: 고름. 0.3 m 자리: 벽에서 멀어 빠짐
    amcl = [(0.0, (1.0, 0.10, 0.0)), (5.0, (1.0, 0.30, 0.0))]
    odom = [(0.0, (0.0, 0.0, 0.0)), (10.0, (0.0, 0.0, 0.0))]
    states = [(1.0, _state(0.090)), (2.0, _state(0.090, seen=False)), (6.0, _state(0.090))]
    legs = [("edge", "edge 0", 0.5, 9.0)]
    picked, gaps, walls = s.edge_gaps(states, amcl, odom, legs, 0.0, BOUNDS, SQUARE, 0.005)
    assert picked == 2 and gaps == pytest.approx([0.090 - 0.005 - 0.05]) and walls == ["S"]
    # 줄 다리와 시계 차: PC 시각 0.5~9.0이 로봇 시각 100.5~109.0
    assert s.edge_gaps(states, amcl, odom, [("line", "line 0", 0.5, 9.0)], 0.0, BOUNDS, SQUARE, 0)[0] == 0
    assert s.edge_gaps(states, amcl, odom, legs, 100.0, BOUNDS, SQUARE, 0)[0] == 0


def test_far_shift_counts_line_cycles_away_from_the_walls():
    amcl = [(0.0, (1.0, 0.5, 0.0))]
    odom = [(0.0, (0.0, 0.0, 0.0))]
    states = [(1.0, _state(0.0, False, 0.0)), (2.0, _state(0.0, False, 0.01))]
    assert s.far_shift(states, amcl, odom, [("line", "line 3", 0.0, 3.0)], 0.0, BOUNDS) == (2, 1)


def test_legs_from_the_record_end_at_the_next_leg_event():
    rows = [{"t": 1.0, "out": "EventOut", "robot": "pode2", "code": "CLEAN_SENT", "detail": "edge 0 to x"},
            {"t": 2.0, "out": "EventOut", "robot": "pode2", "code": "CLEAN_YIELD", "detail": "y"},
            {"t": 3.0, "out": "EventOut", "robot": "pode2", "code": "CLEAN_SENT", "detail": "edge 1 to x"},
            {"t": 4.0, "out": "EventOut", "robot": "pode2", "code": "CLEAN_EDGE_DONE", "detail": "z"}]
    assert s.legs_from_record(rows) == [("edge", "edge 0", 1.0, 3.0), ("edge", "edge 1", 3.0, 4.0)]


def test_log_counts_and_run_meta():
    text = "[WARN] Lookup would require extrapolation into the future\nControl loop missed its desired rate\n"
    assert s.log_counts(text) == {"extrapolation": 1, "message_filter_drop": 0, "missed_rate": 1,
                                  "no_progress": 0}
    meta = ("12:00:00 시계 차 robot-pc +0.020 s (왕복 절반 0.010 s)\n12:00:01 cpu 기록 시작 robot 1000.5\n"
            "12:00:02 launch 기록 launch_120002.log\n12:10:00 시계 차 robot-pc +0.040 s (왕복 절반 0.010 s)\n")
    off, cpu0, launch, offs = s.run_meta(meta)
    assert off == pytest.approx(0.03) and cpu0 == 1000.5 and launch == "launch_120002.log"


def test_cpu_summary_sums_container_processes_and_reads_throttle_bits():
    rows = [{"t_s": "1.00", "kind": "proc", "name": "component_conta", "cpu_pct": "50.0", "temp_c": "",
             "throttled": ""},
            {"t_s": "1.00", "kind": "board", "name": "", "cpu_pct": "40.0", "temp_c": "60.0",
             "throttled": "0x0"},
            {"t_s": "2.00", "kind": "proc", "name": "component_conta", "cpu_pct": "70.0", "temp_c": "",
             "throttled": ""},
            {"t_s": "2.00", "kind": "board", "name": "", "cpu_pct": "50.0", "temp_c": "62.0",
             "throttled": "0x20002"},
            {"t_s": "9.00", "kind": "board", "name": "", "cpu_pct": "99.0", "temp_c": "70.0",
             "throttled": "0x0"}]
    c = s.cpu_summary(rows, 0.5, 2.5)
    assert c["nav2_container_mean"] == 60.0 and c["board_mean"] == 45.0 and c["temp_max_c"] == 62.0
    assert c["throttle_bits_0_3"] is True
    assert s.cpu_summary(rows[:2], 0.5, 2.5)["throttle_bits_0_3"] is False


def _run(tag, mode, **kw):
    base = {"tag": tag, "mode": mode, "edge_seen_frac": 0.95, "edge_gap_in_2_4cm": 0.95,
            "far_line_shift_nonzero_frac": 0.0, "edge_spin_max_s": 1.2, "clean_stuck": 0,
            "lap_done": "lap 1 ... skipped [] ...", "lap_skipped_none": True, "edge_skipped_none": True,
            "laps_end": True,
            "edge_done": True, "edge_legs_sent": ["edge 0", "edge 1", "edge 2", "edge 3"], "contact": 0,
            "log_counts": {"extrapolation": 1, "missed_rate": 0},
            "cpu_lap": {"board_mean": 60.0, "throttle_bits_0_3": False, "temp_max_c": 60.0, "throttled": ["0x0"],
                        "samples": 100, "throttle_unread": 0, "nav2_container_mean": 80.0}}
    base.update(kw)
    return base


def test_judge_passes_only_when_every_on_run_meets_every_rule():
    runs = [_run("off1", "off"), _run("on1", "on"), _run("on2", "on")]
    assert all(ok in (True, None) for ok, _ in s.judge(runs).values())
    bad = s.judge([_run("off1", "off"), _run("on1", "on"), _run("on2", "on", edge_gap_in_2_4cm=0.89)])
    assert bad["2 gap"][0] is False
    assert s.judge([_run("on1", "on", edge_seen_frac=0.7)])["2 gap"][0] is False
    more_tf = s.judge([_run("off1", "off"), _run("on1", "on", log_counts={"extrapolation": 3,
                                                                           "missed_rate": 0})])
    assert more_tf["tf extrapolation"][0] is False
    hot = s.judge([_run("on1", "on", cpu_lap={"board_mean": 60.0, "throttle_bits_0_3": True, "samples": 9,
                                              "throttle_unread": 0})])
    assert hot["board"][0] is False
    unread = s.judge([_run("on1", "on", cpu_lap={"board_mean": 60.0, "throttle_bits_0_3": False, "samples": 9,
                                                 "throttle_unread": 1})])
    assert unread["board"][0] is False  # 쓰로틀을 못 읽었으면 잰 것이 아니다
    assert s.judge([_run("off1", "off")])["2 gap"][0] is False  # 켬 판이 없으면 채운 것이 아니다


def test_judge_refuses_missing_measurements_and_failed_runs():
    off = _run("off1", "off")
    assert s.judge([off, _run("on1", "on", edge_spin_max_s=None)])["4 spin"][0] is False
    assert s.judge([_run("on1", "on")])["1 stuck"][0] is False  # 끔 판 없이는 견줄 수 없다
    assert s.judge([_run("on1", "on")])["tf extrapolation"][0] is False
    assert s.judge([off, _run("on1", "on", contact=1)])["5 contact"][0] is False
    assert s.judge([_run("off1", "off", contact=1), _run("on1", "on")])["5 contact"][0] is False
    assert s.judge([off, _run("on1", "on", lap_skipped_none=False)])["lap"][0] is False
    assert s.judge([off, _run("on1", "on", edge_legs_sent=["edge 0"])])["lap"][0] is False
    assert s.judge([off, _run("on1", "on", edge_skipped_none=False)])["lap"][0] is False
    many = s.judge([_run("off1", "off", clean_stuck=9), _run("on1", "on", clean_stuck=6)])
    assert many["1 stuck"][0] is True and many["lap"][0] is False  # 5번 넘으면 판 실패


def test_raw_ratios_are_not_rounded_up_to_the_threshold():
    r = _run("on1", "on", edge_gap_in_2_4cm=0.8996)
    assert s.judge([_run("off1", "off"), r])["2 gap"][0] is False


def test_commands_must_cover_the_leg_to_count_as_measured():
    full = [(t / 10, (0.0, 0.5)) for t in range(0, 51)]  # 0~5 s, 10 Hz
    assert s.covers(full, 0.0, 5.0)
    assert not s.covers([], 0.0, 5.0) and not s.covers([(4.9, (0.1, 0.0))], 0.0, 5.0)
    assert not s.covers([(0.1, (0, 0)), (4.9, (0, 0))], 0.0, 5.0)  # 가운데가 빔
    assert not s.covers(full[:10], 0.0, 5.0)  # 끝쪽이 빔


def test_cpu_rows_without_a_throttle_reading_are_counted():
    rows = [{"t_s": "1.00", "kind": "board", "name": "", "cpu_pct": "40.0", "temp_c": "", "throttled": ""},
            {"t_s": "2.00", "kind": "board", "name": "", "cpu_pct": "", "temp_c": "", "throttled": "0x0"}]
    assert s.cpu_summary(rows, 0.0, 3.0)["throttle_unread"] == 1
