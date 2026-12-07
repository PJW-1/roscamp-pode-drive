import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))

import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import people_contacts as pc  # noqa: E402
import people_report as pr  # noqa: E402

CONFIG = ROOT / "tools" / "nav_bench" / "scenarios.yaml"


# ---- 설정 ----
def test_the_config_loads_and_every_scenario_names_known_movers():
    cfg = mv.load(CONFIG)
    assert set(cfg["scenarios"]) == {"a_hall", "b_static", "c_moving", "d_robot", "e_corridor"}
    assert cfg["controllers"] == ["FollowPathGoal", "FollowPathMPPI"]


def test_every_mover_stands_above_the_lidar_plane():
    for m in mv.load(CONFIG)["movers"].values():
        height = m.size[2] if m.shape == "box" else m.size[1]
        assert height >= 0.20, m.name


def test_every_mover_path_stays_inside_the_arena_and_off_the_shelves():
    cfg = mv.load(CONFIG)
    statics = mt.arena_rects()[4:]
    for m in cfg["movers"].values():
        length = mv.path_length(m.path) if len(m.path) > 1 else 0.0
        for k in range(21):
            pose = mv.pose_at(m, length * k / 20)
            assert 0.0 < pose[0] < 1.98 and 0.0 < pose[1] < 0.98, m.name
            shape = mv.mover_shape(m, pose)
            assert min(mv.poly_dist(shape, r) for r in statics) > 0.0, m.name


def test_a_bad_mover_is_refused(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text(CONFIG.read_text(encoding="utf-8").replace("shape: cylinder", "shape: cone"),
                   encoding="utf-8")
    with pytest.raises(ValueError, match="shape"):
        mv.load(bad)


# ---- 움직임 ----
def test_a_mover_goes_back_and_forth_along_its_path():
    m = mv.Mover("p", "box", (0.1, 0.1, 0.2), ((0.0, 0.0), (1.0, 0.0)), 0.5)
    assert mv.pose_at(m, 0.5)[:2] == pytest.approx((0.5, 0.0))
    assert mv.pose_at(m, 1.5)[:2] == pytest.approx((0.5, 0.0))
    assert mv.pose_at(m, 1.5)[2] == pytest.approx(math.pi)
    assert mv.pose_at(m, 2.25)[:2] == pytest.approx((0.25, 0.0))


def test_a_one_way_mover_stops_at_the_end_and_yields_to_the_robot():
    m = mv.Mover("r", "box", (0.1, 0.1, 0.2), ((0.0, 0.0), (1.0, 0.0)), 0.5, once=True,
                 yield_m=0.25)
    assert mv.pose_at(m, 5.0)[:2] == pytest.approx((1.0, 0.0))
    assert mv.step(m, 0.2, 0.1, (0.3, 0.0), mv.pose_at(m, 0.2)) == 0.2
    assert mv.step(m, 0.2, 0.1, (0.9, 0.0), mv.pose_at(m, 0.2)) == pytest.approx(0.25)


def test_a_triggered_mover_waits_until_the_robot_passes_start_x(tmp_path):
    m = mv.Mover("p", "cylinder", (0.04, 0.25), ((1.0, 0.3), (1.0, 0.7)), 0.1, start_x=0.85)
    pose = mv.pose_at(m, 0.0)
    assert mv.step(m, 0.0, 0.5, None, pose) == 0.0  # 로봇 위치를 모르면 출발하지 않는다
    assert mv.step(m, 0.0, 0.5, (0.80, 0.55), pose) == 0.0
    assert mv.step(m, 0.0, 0.5, (0.85, 0.55), pose) == 0.0  # 넘어야 출발한다: 같은 값이면 아직이다
    s = mv.step(m, 0.0, 0.5, (0.86, 0.55), pose)
    assert s == pytest.approx(0.05)
    # 한 번 출발하면 로봇이 물러나도 계속 간다
    assert mv.step(m, s, 0.5, (0.50, 0.55), mv.pose_at(m, s)) == pytest.approx(0.10)
    # start_x가 없는 mover는 로봇과 상관없이 간다
    free = mv.Mover("q", "cylinder", (0.04, 0.25), ((1.0, 0.3), (1.0, 0.7)), 0.1)
    assert mv.step(free, 0.0, 0.5, None, pose) == pytest.approx(0.05)
    # 설정 파일의 start_x를 읽는다
    cfg = tmp_path / "t.yaml"
    text = CONFIG.read_text(encoding="utf-8")
    assert "speed: 0.10" in text
    with_start = text.replace("speed: 0.10", "speed: 0.10" + chr(10) + "    start_x: 0.85", 1)
    cfg.write_text(with_start, encoding="utf-8")
    loaded = mv.load(cfg)["movers"]
    assert [m.start_x for m in loaded.values() if m.start_x is not None] == [0.85]
    # 양보(yield_m)와 같이 쓰면 출발 신호를 잃을 수 있어 받지 않는다
    both = tmp_path / "both.yaml"
    assert "yield_m: 0.25" in text
    with_both = text.replace("yield_m: 0.25", "yield_m: 0.25" + chr(10) + "    start_x: 0.85", 1)
    both.write_text(with_both, encoding="utf-8")
    with pytest.raises(ValueError, match="start_x"):
        mv.load(both)


# ---- 사람 앞 정지 장면(people_stop.yaml): 서 있다 가는 사람 대역 ----
PEOPLE = ROOT / "tools" / "nav_bench" / "people_stop.yaml"


def test_a_holding_mover_stands_at_its_point_then_walks_back():
    m = mv.Mover("p", "cylinder", (0.04, 0.25), ((1.0, 0.3), (1.0, 0.6), (1.0, 0.3)), 0.1,
                 once=True, hold_s=5.0)
    assert mv.pose_at(m, 0.2)[:2] == pytest.approx((1.0, 0.5))
    assert mv.pose_at(m, 0.3)[:2] == pytest.approx((1.0, 0.6))
    assert mv.pose_at(m, 0.3 + 0.5)[:2] == pytest.approx((1.0, 0.6))  # 5 s x 0.1 m/s 동안 그 자리
    assert mv.pose_at(m, 0.3 + 0.5 + 0.1)[:2] == pytest.approx((1.0, 0.5))
    assert mv.pose_at(m, 9.0)[:2] == pytest.approx((1.0, 0.3))  # 끝에 선다
    plain = mv.Mover("q", "cylinder", (0.04, 0.25), m.path, 0.1, once=True)
    assert mv.pose_at(plain, 0.4)[:2] == pytest.approx((1.0, 0.5))


def test_a_hold_needs_a_one_way_path_and_a_point_inside_it(tmp_path):
    base = ("movers:\n  p:\n    shape: cylinder\n    size: [0.04, 0.25]\n"
            "    path: [[1.0, 0.3], [1.0, 0.6], [1.0, 0.3]]\n    speed: 0.1\n")
    for extra in ("    hold_s: 2.0\n", "    once: true\n    hold_s: 2.0\n    hold_at: 2\n",
                  "    once: true\n    hold_s: -1.0\n"):
        bad = tmp_path / "bad.yaml"
        bad.write_text(base + extra + "scenarios:\n  s: [p]\n", encoding="utf-8")
        with pytest.raises(ValueError, match="hold_s"):
            mv.load(bad)


def test_the_people_scenes_load_stay_off_the_shelves_and_cross_the_corridor():
    cfg = mv.load(PEOPLE)
    assert set(cfg["scenarios"]) == {"p_none", "p_pass", "p_stand", "p_long", "p_loop", "p_box",
                                     "p_corridor"}
    assert cfg["controllers"] == ["FollowPathGoal"]
    statics = mt.arena_rects()[4:]
    low, high = cfg["corridor_band"]
    for m in cfg["movers"].values():
        height = m.size[2] if m.shape == "box" else m.size[1]
        assert height >= 0.20, m.name
        length = mv.path_length(m.path) + m.hold_s * m.speed if len(m.path) > 1 else 0.0
        ys = []
        for k in range(41):
            pose = mv.pose_at(m, length * k / 40)
            ys.append(pose[1])
            assert min(mv.poly_dist(mv.mover_shape(m, pose), r) for r in statics) > 0.0, m.name
        if m.name.startswith("p_"):
            # 사람 대역은 틈(통로 밖)에서 나와 통로 가운데를 지난다
            assert min(ys) < low and max(ys) > (low + high) / 2, m.name
    assert {m.hold_s for m in cfg["movers"].values()} == {0.0, 5.0, 30.0}


# ---- 지표 ----
def test_sign_changes_skip_the_deadband():
    assert mt.sign_changes([0.1, -0.1, 0.01, -0.2, 0.3], 0.02) == 2
    assert mt.sign_changes([0.1, 0.005, -0.005, 0.2], 0.02) == 0


def test_a_robot_that_stands_ten_seconds_counts_as_blocked_once():
    truth = [[t * 0.5, 0.0, 0.0, 0.0] for t in range(30)]
    assert mt.blocked_events(truth, 10.0, 0.05) == 1
    moving = [[t * 0.5, t * 0.02, 0.0, 0.0] for t in range(30)]
    assert mt.blocked_events(moving, 10.0, 0.05) == 0


def test_the_body_distance_sees_a_shelf_touch_as_a_collision():
    body = mt.footprint()
    statics = [mv.rect(0.0, 0.0, 1.0, 0.1)]
    near = mt.body_clearance([[0.0, 0.5, 0.2, 0.0]], body, statics, [], [])
    assert near[0][1] == pytest.approx(0.2 - 0.056 - 0.1, abs=1e-6)
    touch = mt.body_clearance([[0.0, 0.5, 0.15, 0.0]], body, statics, [], [])
    assert touch[0][1] == 0.0
    assert mt.events_below(near + touch + near + touch, 0.005) == 2


def test_the_body_distance_includes_moving_obstacles():
    body = mt.footprint()
    m = mv.Mover("p", "cylinder", (0.04, 0.25), ((1.0, 0.5),), 0.0)
    track = [[0.0, [1.0, 0.5, 0.0]]]
    out = mt.body_clearance([[0.0, 0.8, 0.5, 0.0]], body, [], [m], track)
    assert out[0][1] == pytest.approx(1.0 - 0.04 - 0.84, abs=2e-3)


def test_two_crossing_rectangles_touch_even_with_every_corner_outside():
    long_x = mv.rect(-1.0, -0.1, 1.0, 0.1)
    long_y = mv.rect(-0.1, -1.0, 0.1, 1.0)
    assert mv.poly_dist(long_x, long_y) == 0.0
    assert mv.poly_dist(long_x, mv.rect(-1.0, 0.3, 1.0, 0.4)) == pytest.approx(0.2)


def test_the_metrics_count_only_the_leg_between_goal_sent_and_result():
    cfg = mv.load(CONFIG)
    rec = {"scenario": "a_hall", "controller": "FollowPathGoal", "repeat": 0, "status": "SUCCEEDED",
           "t_start": 10.0, "t_end": 20.0, "movers_names": [], "movers": [],
           "truth": [[5.0, 0.0, 0.0, 0.0], [10.0, 1.0, 0.55, 0.0], [20.0, 1.645, 0.55, 0.0]],
           "cmd": [[5.0, 0.0, 0.5], [6.0, 0.0, -0.5], [12.0, 0.1, 0.3]], "scan_min": [[5.0, 0.01]]}
    row = mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())
    assert row["doridori"] == 0 and row["lidar_min_m"] is None
    assert row["path_m"] == pytest.approx(0.645) and row["ok"]


# ---- 3단계: 공정성, 통로 띠, 시간 나누기 ----
def test_the_corridor_scenario_leaves_a_gap_wide_enough_to_stay_in_the_corridor():
    cfg = mv.load(CONFIG)
    low, _ = cfg["corridor_band"]
    for name in cfg["scenarios"]["e_corridor"]:
        m = cfg["movers"][name]
        half = (m.size[1] / 2) if m.shape == "box" else m.size[0]
        for _, y in m.path:
            assert y - half - low >= 0.30 - 1e-9, name


def test_the_run_order_is_abba_so_ten_repeats_start_five_times_with_each():
    names = ["A", "B"]
    orders = [mt.run_order(r, names) for r in range(10)]
    assert orders[:4] == [["A", "B"], ["B", "A"], ["B", "A"], ["A", "B"]]
    assert sum(o[0] == "A" for o in orders) == 5


def test_a_start_pose_off_by_more_than_the_tolerance_is_flagged():
    start = {"x": 0.49, "y": 0.625, "yaw_deg": 110}
    assert not mt.pose_off((0.50, 0.63, math.radians(113)), start, 0.03, 5.0)
    assert mt.pose_off((0.53, 0.625, math.radians(110)), start, 0.03, 5.0)
    assert mt.pose_off((0.49, 0.625, math.radians(100)), start, 0.03, 5.0)
    assert not mt.pose_off((0.49, 0.625, math.radians(110 - 360)), start, 0.03, 5.0)


def test_the_band_check_fails_when_any_point_leaves_the_corridor():
    assert mt.in_band([(0.5, 0.62), (1.0, 0.56), (1.6, 0.55)], (0.405, 0.77))
    assert not mt.in_band([(0.5, 0.62), (1.0, 0.18), (1.6, 0.55)], (0.405, 0.77))
    assert mt.in_band([], (0.405, 0.77)) is None


def test_the_time_split_separates_waiting_turning_stopping_and_driving():
    cmd = [[0.0, 0.0, 0.0], [1.0, 0.0, 1.0], [1.1, 0.0, 1.0], [1.2, 0.0, 0.0], [1.3, 0.1, 0.0],
           [1.4, 0.1, 0.0], [1.5, 0.0, 0.0]]
    split = mt.time_split(cmd, 0.0, 1.5, 0.3)
    assert split["wait_s"] == pytest.approx(1.0)
    assert split["turn_s"] == pytest.approx(0.2)
    assert split["stop_s"] == pytest.approx(0.1)
    assert split["drive_s"] == pytest.approx(0.2)
    assert split["drive_vx"] == pytest.approx(0.1)
    tail = mt.time_split([[0.0, 0.0, 0.0], [1.0, 0.1, 0.0]], 0.0, 3.0, 0.3)
    assert tail["drive_s"] == pytest.approx(2.0)


def test_only_plans_inside_the_leg_window_decide_the_band():
    cfg = mv.load(CONFIG)
    rec = {"scenario": "a_hall", "controller": "FollowPathGoal", "repeat": 0, "status": "SUCCEEDED",
           "t_start": 10.0, "t_end": 20.0, "movers_names": [], "movers": [],
           "plans": [[9.0, [[1.0, 0.18]]], [10.5, [[1.0, 0.56]]]],
           "truth": [[10.0, 0.5, 0.62, 0.0], [20.0, 1.645, 0.55, 0.0]], "cmd": [], "scan_min": []}
    assert mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())["plan_in_band"] is True
    rec["plans"] = [[9.0, [[1.0, 0.56]]]]
    assert mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())["plan_in_band"] is None


def test_a_leg_records_its_start_pose_band_and_time_split():
    cfg = mv.load(CONFIG)
    rec = {"scenario": "a_hall", "controller": "FollowPathGoal", "repeat": 0, "status": "SUCCEEDED",
           "t_start": 10.0, "t_end": 20.0, "movers_names": [], "movers": [],
           "start_pose": [0.50, 0.62, math.radians(108)], "replaced": True,
           "plans": [[10.1, [[0.5, 0.62], [1.0, 0.56], [1.645, 0.55]]]],
           "truth": [[10.0, 0.5, 0.62, 0.0], [20.0, 1.645, 0.55, 0.0]],
           "cmd": [[10.0, 0.0, 0.0], [11.0, 0.1, 0.0], [12.0, 0.1, 0.0]], "scan_min": []}
    row = mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())
    assert row["start_err_m"] == pytest.approx(math.hypot(0.01, 0.005))
    assert row["start_err_deg"] == pytest.approx(2.0)
    assert row["replaced"] is True
    assert row["plan_in_band"] and row["truth_in_band"] and row["in_corridor"]
    assert row["drive_s"] == pytest.approx(9.0)


def test_the_table_keeps_legs_outside_the_corridor_on_their_own_row_with_rates():
    import report
    cfg = mv.load(CONFIG)
    base = {"scenario": "e_corridor", "controller": "FollowPathGoal", "ok": True, "time_s": 30.0,
            "path_m": 1.5, "lidar_min_m": 0.1, "body_min_m": 0.1, "doridori": 6,
            "collisions": 1, "blocked": 0, "cpu_pct": 10.0, "cmd_dt_p95_ms": 52.0,
            "plan_in_band": True, "truth_in_band": True, "in_corridor": True}
    rows = [base, dict(base, in_corridor=False, truth_in_band=False), base]
    text = report.table(rows, cfg)
    corridor = [ln for ln in text.splitlines() if "| 통로 |" in ln]
    outside = [ln for ln in text.splitlines() if "| 밖 |" in ln]
    assert len(corridor) == 1 and len(outside) == 1
    assert "2/2" in corridor[0] and "| 2 (2.0/분, 0.67/m) |" in corridor[0]


# ---- 세 컨트롤러 ----
@pytest.mark.parametrize("n", [2, 3, 4, 5])
def test_controllers_rotate_so_each_takes_every_place_and_follows_every_other_equally(n):
    names = [chr(ord("A") + i) for i in range(n)]
    orders = [mt.run_order(r, names) for r in range(2 * n)]
    for place in range(n):
        assert sorted(o[place] for o in orders) == sorted(names * 2)
    pairs = [(o[i], o[i + 1]) for o in orders for i in range(n - 1)]
    counts = {pairs.count((a, b)) for a in names for b in names if a != b}
    assert len(counts) == 1
    assert [mt.run_order(r, ["A", "B"]) for r in range(4)] == [
        ["A", "B"], ["B", "A"], ["B", "A"], ["A", "B"]]


def test_welch_gives_the_difference_its_standard_error_and_t():
    diff, se, t = mt.welch([10.0, 12.0, 14.0], [7.0, 8.0, 9.0])
    assert diff == pytest.approx(4.0)
    assert se == pytest.approx(math.sqrt(4.0 / 3 + 1.0 / 3))
    assert t == pytest.approx(diff / se)
    assert mt.welch([1.0], [2.0, 3.0]) == (None, None, None)


def test_the_report_takes_the_controllers_from_the_legs_and_names_rl(tmp_path):
    import report
    cfg = mv.load(CONFIG)
    base = {"scenario": "a_hall", "controller": "FollowPathGoal", "ok": True, "time_s": 10.0,
            "path_m": 1.5, "lidar_min_m": 0.1, "body_min_m": 0.1, "doridori": 6,
            "collisions": 0, "blocked": 0, "cpu_pct": 10.0, "cmd_dt_p95_ms": 52.0,
            "plan_in_band": True, "truth_in_band": True, "in_corridor": True, "drive_vx": 0.2}
    rows = [dict(base, time_s=t) for t in (10.0, 11.0)] + \
           [dict(base, controller="FollowPathRL", time_s=t) for t in (6.0, 7.0)]
    cfg = report.with_controllers(cfg, rows)
    assert cfg["controllers"] == ["FollowPathGoal", "FollowPathMPPI", "FollowPathRL"]
    assert report.label("FollowPathRL") == "RL" and report.label("FollowPathGoal") == "RPP"
    assert report.label("FollowPathRLShim") == "RL+shim"
    assert report.label("FollowPathRLAlone") == "RL alone"
    assert report.label("FollowPathRLShimC") == "RL+shim c"
    assert report.label("FollowPathRLShimACD") == "RL+shim acd"
    assert any("| FollowPathRL |" in ln for ln in report.table(rows, cfg).splitlines())
    diffs = report.diff_table(rows, cfg)
    line = next(ln for ln in diffs.splitlines() if ln.startswith("| a_hall | RL - RPP | 시간 s"))
    assert "-4.00 ± 0.71" in line and "t -5.7" in line
    pytest.importorskip("matplotlib")
    report.figure(rows, cfg, tmp_path / "compare.png")
    assert (tmp_path / "compare.png").stat().st_size > 0


def test_the_track_plot_draws_a_config_with_one_scenario(tmp_path):
    import report
    pytest.importorskip("matplotlib")
    cfg = {"scenarios": {"a_hall": {}}, "controllers": ["FollowPathGoal"]}
    raw = [{"scenario": "a_hall", "controller": "FollowPathGoal",
            "truth": [[0.0, 0.2, 0.2, 0.0], [0.1, 0.3, 0.2, 0.0]]}]
    report.tracks(raw, cfg, tmp_path / "tracks.png")
    assert (tmp_path / "tracks.png").stat().st_size > 0


# ---- MPPI 경량화 1단계: 경로 추종 오차, 각가속도 · 각저크, 주기 놓침, 전체 판 집계 ----
def test_the_path_error_is_the_side_distance_to_the_latest_plan():
    plans = [[0.0, [[0.0, 0.0], [1.0, 0.0]]], [5.0, [[0.0, 0.1], [1.0, 0.1]]]]
    truth = [[1.0, 0.2, 0.02, 0.0], [2.0, 0.5, -0.04, 0.0], [6.0, 0.5, 0.1, 0.0]]
    mean, p95, top = mt.path_error(truth, plans)
    assert mean == pytest.approx(0.02)
    assert top == pytest.approx(0.04)
    assert p95 == pytest.approx(0.04)
    # 계획보다 앞선 점은 세지 않고, 계획이 없으면 None이다
    assert mt.path_error([[-1.0, 0.0, 0.5, 0.0]], plans) == (None, None, None)
    assert mt.path_error(truth, []) == (None, None, None)


def test_the_path_error_measures_to_the_segment_not_only_the_points():
    plans = [[0.0, [[0.0, 0.0], [1.0, 1.0]]]]
    mean, _, _ = mt.path_error([[1.0, 1.0, 0.0, 0.0]], plans)
    assert mean == pytest.approx(math.sqrt(0.5))


def test_w_rates_use_the_command_period_and_cut_at_one_and_a_half_periods():
    # 20 Hz: w가 0.05마다 0.1씩 늘면 각가속도 2, 각저크 0
    cmd = [[0.05 * i, 0.1, 0.1 * i] for i in range(5)]
    acc, jerk = mt.w_rates(cmd, 0.05)
    assert acc == pytest.approx(2.0) and jerk == pytest.approx(0.0)
    # 0.075 s를 넘는 틈에서 끊는다: 틈을 넘는 차분은 세지 않는다
    gap = [[0.0, 0.0, 0.0], [0.05, 0.0, 0.1], [0.20, 0.0, 5.0], [0.25, 0.0, 5.1]]
    acc, _ = mt.w_rates(gap, 0.05)
    assert acc == pytest.approx(2.0)
    # 10 Hz는 0.1이 주기라 0.15 s 이하의 틈은 이어진다
    slow = [[0.0, 0.0, 0.0], [0.1, 0.0, 0.1], [0.24, 0.0, 0.2]]
    acc, jerk = mt.w_rates(slow, 0.1)
    assert acc == pytest.approx(1.0) and jerk == pytest.approx(0.0)
    assert mt.w_rates([[0.0, 0.0, 0.0]], 0.05) == (None, None)


def test_missed_loops_are_counted_between_the_wall_times_of_the_leg():
    lines = [
        "[component_container_isolated-5] [WARN] [1764490000.500000000] [pode1.controller_server]:"
        " Control loop missed its desired rate of 20.0000 Hz. Current loop rate is 14.1 Hz.",
        "[controller_server-5] [WARN] [1764490003.000000000] [pode1.controller_server]:"
        " Control loop missed its desired rate of 10.0000Hz",
        "[controller_server-5] [WARN] [1764490004.000000000] [pode1.controller_server]: other",
        "[controller_server-5] [WARN] [1764490009.000000000] [pode1.controller_server]:"
        " Control loop missed its desired rate of 20.0000 Hz",
    ]
    stamps = mt.missed_loop_times(lines)
    assert stamps == pytest.approx([1764490000.5, 1764490003.0, 1764490009.0])
    assert mt.count_between(stamps, 1764490000.0, 1764490005.0) == 2
    assert mt.count_between(stamps, 1764490005.0, 1764490008.0) == 0


def test_a_leg_reports_path_error_w_rates_and_missed_loops():
    cfg = dict(mv.load(CONFIG), cmd_period_s=0.05)
    rec = {"scenario": "a_hall", "controller": "FollowPathGoal", "repeat": 0, "status": "SUCCEEDED",
           "t_start": 10.0, "t_end": 20.0, "movers_names": [], "movers": [],
           "plans": [[10.0, [[0.5, 0.55], [1.645, 0.55]]]],
           "truth": [[10.0, 0.5, 0.57, 0.0], [20.0, 1.645, 0.55, 0.0]],
           "cmd": [[10.0 + 0.05 * i, 0.1, 0.1 * i] for i in range(5)], "scan_min": [],
           "wall_t0": 100.0, "wall_t1": 110.0}
    row = mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects(), missed=[99.0, 105.0, 111.0])
    assert row["path_err_mean_m"] == pytest.approx(0.01)
    assert row["path_err_max_m"] == pytest.approx(0.02)
    assert row["w_acc_rms"] == pytest.approx(2.0)
    assert row["w_jerk_rms"] == pytest.approx(0.0)
    assert row["missed_loops"] == 1
    # 시뮬 시간 / 벽시계 시간: 1보다 많이 작으면 PC가 밀린 판이다
    assert mt.leg_metrics(dict(rec, wall_s=20.0), cfg, mt.footprint(),
                          mt.arena_rects())["rtf"] == pytest.approx(0.5)
    # 로그를 주지 않거나 벽시계가 없는 옛 기록이면 None
    assert mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())["missed_loops"] is None
    old = {k: v for k, v in rec.items() if not k.startswith("wall_t")}
    assert mt.leg_metrics(old, cfg, mt.footprint(), mt.arena_rects(),
                          missed=[105.0])["missed_loops"] is None


def test_the_totals_count_success_and_contact_over_every_leg_inside_and_outside_the_corridor():
    import report
    cfg = mv.load(CONFIG)
    base = {"scenario": "e_corridor", "controller": "FollowPathGoal", "ok": True, "time_s": 30.0,
            "path_m": 1.5, "lidar_min_m": 0.1, "body_min_m": 0.1, "doridori": 6,
            "collisions": 0, "blocked": 0, "cpu_pct": 10.0, "cmd_dt_p95_ms": 52.0,
            "plan_in_band": True, "truth_in_band": True, "in_corridor": True,
            "status": "SUCCEEDED", "w_jerk_rms": 4.0, "path_err_mean_m": 0.01,
            "path_err_p95_m": 0.02, "missed_loops": 0, "rtf": 1.0}
    rows = [base, dict(base, in_corridor=False, ok=False, collisions=2, body_min_m=0.0,
                       status="ABORTED", blocked=1, missed_loops=3, rtf=0.4),
            dict(base, time_s=32.0)]
    text = report.totals_table(rows, cfg)
    line = next(ln for ln in text.splitlines() if ln.startswith("| e_corridor | RPP |"))
    cells = [c.strip() for c in line.strip().strip("|").split("|")]
    # 판 수, 성공, 접촉 판, BLOCKED, 통로 밖 판은 세 판 모두에서 센다
    assert cells[2:4] == ["3", "2/3"]
    assert cells[4] == "31.0 ± 1.0"  # 성공 판 시간 평균 ± SE
    assert cells[5] == "0.000"  # 몸 여유 최솟값
    assert cells[6] == "1" and cells[7] == "1"  # 접촉 판, BLOCKED
    assert cells[-2] == "1"  # 통로 밖 판
    assert cells[-3] == "3"  # 주기 놓침 합
    assert cells[-1] == "1"  # 실시간 비 0.9 미만 판
    # 실시간 비가 0이면 밀린 판으로 세고, 모르는 판이 있으면 '-'
    zero = report.totals_table([dict(base, rtf=0.0)], cfg).splitlines()[-1]
    assert zero.rstrip(" |").endswith("| 1")
    unknown = report.totals_table([dict(base, rtf=None)], cfg).splitlines()[-1]
    assert unknown.rstrip(" |").endswith("| -")
    solo = [dict(base, controller="FollowPathMPPI_L0")]
    one = report.totals_table(solo, report.with_controllers(cfg, solo))
    assert "| 30.0 ± - |" in one and "| MPPI L0 |" in one  # 한 판이면 SE 없음


def test_paired_differences_match_the_same_repeat_number():
    import report
    rows = [{"scenario": "s", "controller": c, "repeat": r, "ok": True, "time_s": t}
            for c, r, t in (("A", 0, 10.0), ("A", 1, 12.0), ("B", 0, 11.0), ("B", 1, 14.0),
                            ("B", 2, 99.0))]
    diff, se, n = report.paired(rows, "s", "A", "B", "time_s")
    assert n == 2 and diff == pytest.approx(1.5) and se == pytest.approx(0.5)


# ---- MPPI 단계 overrides와 장면 파일 ----
LEVEL_DIR = ROOT / "sim" / "fleet_gz_sim" / "nav_overrides"
LIGHT = ROOT / "docs" / "mppi_light_2026-11-27"


def test_the_mppi_level_files_are_the_generated_copies_of_followpathmppi():
    import yaml

    import mppi_levels as ml
    nav = yaml.safe_load((ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml")
                         .read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]
    full = nav["FollowPathMPPI"]
    for hz, names in ((20, ["L0", "L1", "L2"]), (10, ["L3", "L4"])):
        path = LEVEL_DIR / f"mppi_levels_{hz}hz.yaml"
        assert path.read_text(encoding="utf-8") == ml.render(hz), path
        server = yaml.safe_load(path.read_text(encoding="utf-8"))["controller_server"][
            "ros__parameters"]
        ids = [f"FollowPathMPPI_{n}" for n in names]
        # 자동 등록되는 FollowPathMPPI 없이 목록 전체를 적는다
        assert server["controller_plugins"] == [*nav["controller_plugins"], *ids]
        assert server["controller_frequency"] == float(hz)
        for n, cid in zip(names, ids, strict=True):
            batch, steps, dt = ml.LEVELS[n]
            level = server[cid]
            assert (level["batch_size"], level["time_steps"], level["model_dt"]) == (
                batch, steps, dt)
            assert level["vx_max"] == 0.12
            assert dt == pytest.approx(1.0 / hz)
            same = {k: v for k, v in level.items() if k not in ml.CHANGED}
            assert same == {k: v for k, v in full.items() if k not in ml.CHANGED}
    assert ml.LEVELS == {"L0": (1000, 83, 0.05), "L1": (500, 56, 0.05), "L2": (300, 40, 0.05),
                         "L3": (200, 20, 0.1), "L4": (100, 15, 0.1)}


@pytest.mark.parametrize("name", ["q2e3.yaml", "gz_demo.yaml"])
def test_the_scene_files_start_and_end_off_the_v7_shelves(name):
    cfg = mv.load(LIGHT / name)
    body, statics = mt.footprint(), mt.arena_rects()
    for key in ("start", "goal"):
        p = cfg[key]
        shape = mv.to_world(body, p["x"], p["y"], math.radians(p["yaw_deg"]))
        assert min(mv.poly_dist(shape, r) for r in statics) > 0.02, (name, key)


def test_the_verdict_can_pick_corridor_legs_by_the_real_track_and_skips_absent_levels(
        tmp_path, capsys, monkeypatch):
    import csv
    import importlib.util
    spec = importlib.util.spec_from_file_location("verdict", LIGHT / "verdict.py")
    vd = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vd)
    cols = ["scenario", "controller", "ok", "time_s", "collisions", "in_corridor",
            "truth_in_band", "rtf"]
    rows = []
    # L0 세 판은 계획 · 궤적 모두 띠 안, L1 세 판은 궤적만 띠 안(계획이 잠깐 벗어남)
    for t in (10.0, 11.0, 12.0):
        rows.append(["s", "FollowPathMPPI_L0", "True", t, 0, "True", "True", 1.0])
        rows.append(["s", "FollowPathMPPI_L1", "True", t + 0.5, 0, "False", "True", 0.5])
    a = tmp_path / "a.csv"
    with open(a, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(rows)

    def run(*flags):
        monkeypatch.setattr(vd.sys, "argv", ["verdict.py", *flags, str(a), "--"])
        vd.main()
        out = capsys.readouterr().out
        # 돌지 않은 단계는 표에 없다
        assert "L2" not in out and "L4" not in out and "FollowPathGoal" not in out
        return next(ln for ln in out.splitlines() if "FollowPathMPPI_L1 -" in ln), out

    both, _ = run()
    assert "- (0/3판, 통로 판)" in both and both.endswith("| 3 vs 0 | 판정 불가 |")
    truth, out = run("--truth-band")
    assert "+0.50 ± 0.82 (3/3판, 실제 궤적 통로 판)" in truth and truth.endswith("| 같다 |")
    assert "모든 장면에서 L0와 같다: FollowPathMPPI_L1" in out

    # 돈 단계의 판이 한 장면에서 빠지면 그 장면은 판정 불가이고 후보가 되지 않는다
    with open(a, "a", newline="", encoding="utf-8") as f:
        csv.writer(f).writerow(["t", "FollowPathMPPI_L0", "True", 10.0, 0, "True", "True", 1.0])
    _, out = run("--truth-band")
    lost = next(ln for ln in out.splitlines() if ln.startswith("| t | FollowPathMPPI_L1 -"))
    assert lost.endswith("| 판정 불가 |") and "모든 장면에서 L0와 같다: 없음" in out

    # 실제 궤적을 모르는 판이 있으면 실제 궤적 기준 시간은 판정 불가
    rows[0][6] = ""
    with open(a, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(rows)
    unknown, _ = run("--truth-band")
    assert unknown.endswith("| 판정 불가 |")


def test_people_report_times_the_stop_and_the_restart_around_a_standing_person():
    cfg = mv.load(PEOPLE)
    # 로봇: 0.1 m/s로 x 0.80 -> 0.95, t 8 s까지 서 있다가 다시 간다. 사람: (1.139, 0.58)에 서 있다가 t 7 s에 틈으로
    truth, track, waits = [], [], []
    for k in range(240):
        t = 0.05 * k
        x = min(0.80 + 0.1 * t, 0.95) if t < 8.0 else 0.95 + 0.1 * (t - 8.0)
        truth.append([t, x, 0.58, 0.0])
        track.append([t, [1.139, 0.58 if t < 7.0 else 0.31, 0.0]])
        waits.append([t, 2.0 <= t < 8.0])
    rec = {"scenario": "p_stand", "repeat": 0, "status": "SUCCEEDED", "t_start": 0.0,
           "t_end": 11.95, "truth": truth, "movers": track, "movers_names": ["p_stand"],
           "people_wait": waits}
    row = pr.leg_people(rec, cfg, mt.footprint())
    assert row["contacts"] == 0
    assert row["person_min_m"] == pytest.approx(1.139 - 0.04 - 0.95 - 0.04, abs=0.005)
    assert 1.5 < row["stop_s"] < 1.8  # 띠에는 처음부터 들었고 1.5 s에 선다(속도 창 0.2 s)
    assert row["resume_s"] == pytest.approx(1.0, abs=0.15)
    assert row["waits"] == 1 and row["wait_s"] == pytest.approx(6.0, abs=0.06)
    empty = dict(rec, scenario="p_none", movers_names=[], people_wait=[])
    assert pr.leg_people(empty, cfg, mt.footprint())["person_min_m"] is None
    assert row["entered"] and row["closer_m"] == pytest.approx(0.0, abs=1e-9)


def _standing_leg(robot_x, scenario="p_stand"):
    """사람이 (1.139, 0.58)에 t 7 s까지 서 있다. robot_x(t)가 로봇 x."""
    truth, track = [], []
    for k in range(240):
        t = 0.05 * k
        truth.append([t, robot_x(t), 0.58, 0.0])
        track.append([t, [1.139, 0.58 if t < 7.0 else 0.31, 0.0]])
    return {"scenario": scenario, "repeat": 0, "status": "SUCCEEDED", "t_start": 0.0,
            "t_end": 11.95, "truth": truth, "movers": track, "movers_names": [scenario],
            "people_wait": []}


def test_people_report_counts_legs_without_a_stop_or_restart_as_failures():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    good = pr.leg_people(_standing_leg(
        lambda t: min(0.80 + 0.1 * t, 0.95) if t < 8.0 else 0.95 + 0.1 * (t - 8.0)), cfg, body)
    # 서지 않고 사람 바로 앞까지 기어간다(0.01 m/s 넘게): 정지 없음
    creep = pr.leg_people(_standing_leg(lambda t: 0.80 + min(0.1 * t, 0.15 + 0.012 * t)), cfg, body)
    # 서기는 했지만 끝까지 다시 가지 않는다
    stuck = pr.leg_people(_standing_leg(lambda t: min(0.80 + 0.1 * t, 0.95)), cfg, body)
    # 선 뒤 2 cm 더 다가간다(G5)
    closer = pr.leg_people(_standing_leg(
        lambda t: min(0.80 + 0.1 * t, 0.95) + (0.02 if 4.0 <= t < 8.0 else 0.0)
        if t < 8.0 else 0.97 + 0.1 * (t - 8.0)), cfg, body)
    assert creep["stop_s"] is None and creep["entered"]
    assert stuck["stop_s"] is not None and stuck["resume_s"] is None
    assert closer["closer_m"] == pytest.approx(0.02, abs=0.002)
    s = pr.summarize([good, creep, stuck, closer])["p_stand"]
    assert s["legs"] == 4
    assert s["stop_missing"] == 1
    assert s["resume_missing"] == 1  # 선 판 가운데 다시 가지 않은 판
    assert s["not_entered"] == 0
    assert s["closer_m_max"] == pytest.approx(0.02, abs=0.002)
    assert s["stop_s_max"] == pytest.approx(good["stop_s"], abs=0.2)


def test_people_report_counts_legs_without_data_and_bad_starts():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    good = _standing_leg(
        lambda t: min(0.80 + 0.1 * t, 0.95) if t < 8.0 else 0.95 + 0.1 * (t - 8.0))
    good["start_ok"] = True
    no_truth = dict(good, truth=[], start_ok=True)
    no_movers = dict(good, movers=[], start_ok=False)
    bad_start = dict(good, start_ok=False)
    rows = [pr.leg_people(r, cfg, body) for r in (good, no_truth, no_movers, bad_start)]
    assert [r["no_data"] for r in rows] == [False, True, True, False]
    assert [r["start_ok"] for r in rows] == [True, True, False, False]
    s = pr.summarize(rows)["p_stand"]
    assert s["legs"] == 4
    assert s["no_data"] == 2
    assert s["start_bad"] == 2
    assert s["not_entered"] == 0 and s["stop_missing"] == 0
    none = dict(good, scenario="p_none", movers_names=[], movers=[], truth=[])
    assert pr.summarize([pr.leg_people(none, cfg, body)])["p_none"]["no_data"] == 1


def _turning_leg(go_at, stop_again_at=None):
    """12-05 p_stand 9 꼴: 로봇이 x 0.95에 서고 t 4 s에 제자리에서 yaw -0.9로 돈다. 사람은 (1.139, 0.58)에
    t 7 s까지 서 있다가 틈으로 간다. 로봇은 go_at s에 그 방향으로 다시 간다. stop_again_at이 있으면 그때
    다시 서서 끝까지 서 있다."""
    truth, track = [], []
    for k in range(240):
        t = 0.05 * k
        yaw = 0.0 if t < 4.0 else -0.9
        if t < go_at:
            x, y = min(0.80 + 0.1 * t, 0.95), 0.58
        else:
            run = 0.1 * (min(t, stop_again_at) - go_at if stop_again_at is not None else t - go_at)
            x, y = 0.95 + run * math.cos(yaw), 0.58 + run * math.sin(yaw)
        truth.append([t, x, y, yaw])
        track.append([t, [1.139, 0.58 if t < 7.0 else 0.31, 0.0]])
    return {"scenario": "p_stand", "repeat": 0, "status": "SUCCEEDED", "t_start": 0.0,
            "t_end": 11.95, "truth": truth, "movers": track, "movers_names": ["p_stand"],
            "people_wait": []}


def test_resume_fixed_s_times_the_restart_from_the_band_held_at_the_stop():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    # 사람이 떠나고(7 s) 1 s 뒤 간다. 곧은 띠(resume_s)는 4 s 회전을 "나감"으로 세지만 고정 띠는 세지 않는다
    row = pr.leg_people(_turning_leg(8.0), cfg, body)
    assert row["resume_s"] == pytest.approx(4.0, abs=0.15)
    assert row["resume_fixed_s"] == pytest.approx(1.0, abs=0.15)
    # 사람이 고정 띠에 그대로 있는데 간다(6 s) 그리고 계속 간다: 사람이 나간 때(7 s) 이미 움직이고 있으므로 0,
    # 일찍 감은 따로 적는다(Codex 1회차: 음수 값으로 G3를 통과시키지 않는다)
    early = pr.leg_people(_turning_leg(6.0), cfg, body)
    assert early["resume_fixed_s"] == pytest.approx(0.0, abs=0.15)
    assert early["resume_fixed_early_go"] is True and row["resume_fixed_early_go"] is False
    # 일찍 갔다가(6 s) 다시 서고(6.5 s), 사람이 나간 뒤에는 움직이지 않는다: 못 찾음(G3 실패)
    restop = pr.leg_people(_turning_leg(6.0, stop_again_at=6.5), cfg, body)
    assert restop["resume_fixed_early_go"] is True and restop["resume_fixed_s"] is None
    # 서기만 하고 다시 가지 않는다
    stuck = pr.leg_people(_turning_leg(99.0), cfg, body)
    assert stuck["stop_s"] is not None and stuck["resume_fixed_s"] is None
    s = pr.summarize([row, early, restop, stuck])["p_stand"]
    assert s["resume_fixed_s_max"] == pytest.approx(1.0, abs=0.15)
    assert s["resume_fixed_missing"] == 2
    assert s["resume_fixed_early"] == 2
    # 기존 칸은 그대로 있다
    assert {"resume_s", "resume_missing", "resume_s_max"} <= set(row) | set(s)


def _leg(person_y, robot):
    """로봇은 x 0.80에서 0.1 m/s로 와서 0.95에 선다(1.5 s). person_y(t): (1.139, y)의 사람.
    robot(t): 1.5 s 뒤 (x, y, yaw), None이면 (0.95, 0.58, 0.0)에 서 있다."""
    truth, track = [], []
    for k in range(300):
        t = 0.05 * k
        pose = robot(t) if t >= 1.5 else None
        truth.append([t, *(pose or (min(0.80 + 0.1 * t, 0.95), 0.58, 0.0))])
        track.append([t, [1.139, person_y(t), 0.0]])
    return {"scenario": "p_pass", "repeat": 0, "status": "SUCCEEDED", "t_start": 0.0,
            "t_end": 14.95, "truth": truth, "movers": track, "movers_names": ["p_pass"],
            "people_wait": []}


def _drive_from(go_at, turn_s=0.0, turn_rps=1.0):
    """go_at s부터 turn_s 동안 제자리에서 turn_rps로 돌고, 그 뒤 그 방향으로 0.1 m/s."""
    def robot(t):
        if t < go_at:
            return 0.95, 0.58, 0.0
        yaw = turn_rps * min(t - go_at, turn_s)
        run = 0.1 * max(0.0, t - go_at - turn_s)
        return 0.95 + run * math.cos(yaw), 0.58 + run * math.sin(yaw), yaw
    return robot


def test_resume_last_s_times_the_restart_from_the_last_exit_before_the_robot_left():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    # p_pass 꼴: 띠 안(0.58) -> 북쪽으로 나감(6 s, 0.70) -> 돌아오며 다시 듦(7 s) -> 남쪽으로 나감(8 s) -> 로봇 9 s에 감
    def back_and_forth(t):
        return 0.58 if t < 6.0 else 0.70 if t < 7.0 else 0.58 if t < 8.0 else 0.31
    row = pr.leg_people(_leg(back_and_forth, _drive_from(9.0)), cfg, body)
    assert row["resume_fixed_s"] == pytest.approx(3.0, abs=0.15)  # 옛 정의: 처음 나간 때부터
    assert row["resume_last_s"] == pytest.approx(1.0, abs=0.15)
    assert row["resume_last_early_go"] is False
    assert row["turn_s"] == pytest.approx(0.0, abs=1e-9)
    # 사람이 북쪽에 나가 있는 사이(6.5 s)에 갔다: 그때까지의 마지막 나감(6 s)부터, 음수 없음
    gap = pr.leg_people(_leg(back_and_forth, _drive_from(6.5)), cfg, body)
    assert gap["resume_last_s"] == pytest.approx(0.5, abs=0.15)
    assert gap["resume_last_early_go"] is False
    # 사람이 띠에 있는 동안(5 s) 가기 시작해 계속 간다: 일찍 감, 값은 사람이 나간 때 이미 움직이고 있어 0
    early = pr.leg_people(_leg(back_and_forth, _drive_from(5.0)), cfg, body)
    assert early["resume_last_early_go"] is True
    assert early["resume_last_s"] == pytest.approx(0.0, abs=0.15)
    # 마지막으로 나간 뒤 끝까지 가지 않는다: 못 찾음
    stuck = pr.leg_people(_leg(back_and_forth, lambda t: (0.95, 0.58, 0.0)), cfg, body)
    assert stuck["stop_s"] is not None and stuck["resume_last_s"] is None
    assert stuck["turn_s"] is None
    s = pr.summarize([row, gap, early, stuck])["p_pass"]
    assert s["resume_last_s_max"] == pytest.approx(1.0, abs=0.15)
    assert s["resume_last_missing"] == 1
    assert s["resume_last_early"] == 1
    assert all(r["resume_last_s"] >= 0 for r in (row, gap, early))


def test_a_turn_in_place_counts_as_leaving_and_its_time_is_kept_apart():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    # 사람이 7 s에 나가고 로봇은 8 s부터 1 s 동안 1 rad/s로 돈 뒤 9 s에 앞으로 간다
    row = pr.leg_people(_leg(lambda t: 0.58 if t < 7.0 else 0.31, _drive_from(8.0, 1.0)), cfg, body)
    assert row["resume_last_s"] == pytest.approx(1.0, abs=0.15)
    assert row["turn_s"] == pytest.approx(1.0, abs=0.15)
    assert row["resume_fixed_s"] == pytest.approx(2.0, abs=0.15)  # 옛 정의는 회전을 세지 않는다
    # 0.1 rad/s 밑의 느린 돌기는 떠남이 아니다(서 있는 로봇의 yaw 흔들림)
    slow = pr.leg_people(_leg(lambda t: 0.58 if t < 7.0 else 0.31, _drive_from(8.0, 1.0, 0.05)),
                         cfg, body)
    assert slow["resume_last_s"] == pytest.approx(2.0, abs=0.15)
    assert slow["turn_s"] == pytest.approx(0.0, abs=1e-9)
    # 사람이 띠에 있는 동안 돈다: 일찍 감
    early = pr.leg_people(_leg(lambda t: 0.58 if t < 7.0 else 0.31, _drive_from(6.0, 2.0)), cfg,
                          body)
    assert early["resume_last_early_go"] is True
    s = pr.summarize([row, slow, early])["p_pass"]
    assert early["turn_s"] == pytest.approx(1.0, abs=0.15)  # 떠남(사람이 나간 7 s)부터 앞으로 갈 때까지
    assert s["turn_s_max"] == pytest.approx(max(r["turn_s"] for r in (row, slow, early)), abs=1e-9)


def test_people_contacts_tells_robot_speed_wait_and_person_speed_for_each_contact():
    cfg = mv.load(PEOPLE)
    body = mt.footprint()
    # 로봇은 (0.95, 0.58)에 서서 기다리고, 사람은 북쪽에서 0.1 m/s로 내려와 로봇 옆구리에 닿았다가 돌아간다
    truth, track, waits = [], [], []
    for k in range(200):
        t = 0.05 * k
        truth.append([t, 0.95, 0.58, 0.0])
        y = 0.80 - 0.1 * t if t < 2.0 else 0.60 + 0.1 * (t - 2.0)
        track.append([t, [0.95, y, 0.0]])
        waits.append([t, True])
    rec = {"scenario": "p_loop", "repeat": 0, "status": "TIMEOUT", "t_start": 0.0,
           "t_end": 9.95, "truth": truth, "movers": track, "movers_names": ["p_loop"],
           "people_wait": waits, "people_diag": [[0.0, {"state": "wait"}]]}
    [c] = pc.contacts(rec, cfg, body)
    assert c["robot_mps"] == pytest.approx(0.0, abs=1e-9)
    assert c["people_wait"] is True and c["diag_state"] == "wait"
    assert c["person_mps"] == pytest.approx(0.1, abs=0.01)
    assert c["min_m"] <= cfg["collision_m"] and c["until"] >= c["t"]
    assert pc.contacts(dict(rec, movers_names=[]), cfg, body) == []


# ---- 12-07 비전 대역이 볼 대역 표시(bench_node --markers, 기본 끔) ----
def test_a_box_mover_is_shown_as_a_cube_on_the_obstacle_markers():
    box = mv.Mover("b", "box", (0.08, 0.06, 0.25), ((1.0, 0.5),), 0.0)
    spec = mv.marker_spec(box, (1.0, 0.5, 0.3))
    assert spec["topic"] == "/sim/obstacle_markers" and spec["type"] == "CUBE"
    assert (spec["x"], spec["y"], spec["z"], spec["yaw"]) == (1.0, 0.5, 0.125, 0.3)
    assert spec["scale"] == (0.08, 0.06, 0.25)


def test_a_cylinder_mover_is_shown_as_a_cylinder_on_the_person_markers():
    person = mv.Mover("p", "cylinder", (0.04, 0.25), ((1.139, 0.31),), 0.1)
    spec = mv.marker_spec(person, (1.139, 0.58, 1.57))
    assert spec["topic"] == "/sim/person_markers" and spec["type"] == "CYLINDER"
    assert (spec["x"], spec["y"], spec["z"]) == (1.139, 0.58, 0.125)
    # 비전 대역은 scale.x / 2를 반지름으로 읽는다(vision_cone.disc_from_marker)
    assert spec["scale"] == (0.08, 0.08, 0.25)


def test_the_markers_are_off_by_default_and_run_bench_turns_them_on_by_env():
    bench = (ROOT / "tools" / "nav_bench" / "bench_node.py").read_text(encoding="utf-8")
    assert 'ap.add_argument("--markers", action="store_true"' in bench
    assert "markers=args.markers" in bench
    run = (ROOT / "tools" / "nav_bench" / "run_bench.sh").read_text(encoding="utf-8")
    assert "${BENCH_MARKERS:+--markers}" in run
