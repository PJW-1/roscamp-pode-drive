"""발자국 막힘 판정 Gazebo 칸 판정 도구: 몸-상자 틈, 상자 때문에 기다림 · 실패, 사건 수.
ROS 없이 돈다."""
import math

import pytest
from fleet_gz_sim import footprint_judge as fj

# 몸: 앞 0.04, 뒤 0.08, 반폭 0.056인 사각형(시험용). 실제 판정은 nav2_params 다각형을 쓴다
BODY = [(0.04, -0.056), (0.04, 0.056), (-0.08, 0.056), (-0.08, -0.056)]
BOX = {"x": 1.715, "y": 0.746, "yaw": math.pi / 2, "sx": 0.08, "sy": 0.08}
SPEC = [BOX["x"], BOX["y"], BOX["yaw"], 0.08, 0.08]
SOUTH = -math.pi / 2
# 상자 옆 다리의 끝 조각: 급행을 동쪽으로 X_E(1.63, 0.89)까지, 거기서 남쪽으로 N_E(1.63, 0.65)
PATH = [[1.20, 0.89], [1.63, 0.89], [1.63, 0.65]]


# ---- 다각형 틈 ----
def test_gap_is_zero_when_shapes_overlap_and_positive_when_apart():
    square = fj.box_polygon(BOX)
    # 선(x 1.63)을 따라 북쪽을 보는 몸: 옆 끝 1.686이 상자 면 1.675를 1.1 cm 넘는다
    assert fj.body_box_gap((1.63, 0.746, math.pi / 2), BODY, BOX) == 0.0
    # 서쪽으로 2 cm 비키면 면 사이 0.009
    assert fj.body_box_gap((1.61, 0.746, math.pi / 2), BODY, BOX) == pytest.approx(0.009)
    assert fj.polygon_gap(square, square) == 0.0


def test_gap_catches_an_offset_along_the_track_that_centre_distance_misses():
    """검토 반례: 옆 0.085 · 앞뒤 0.080이면 중심 거리 0.117(> 0.096)이지만
    몸 뒤쪽이 상자와 겹친다."""
    pose = (1.63, 0.746 - 0.080, SOUTH)  # 남쪽을 보고 상자를 0.08 지남: 뒤 0.08이 상자 쪽
    assert math.dist(pose[:2], (BOX["x"], BOX["y"])) > 0.096
    assert fj.body_box_gap(pose, BODY, BOX) == 0.0


def test_gap_handles_a_concave_polygon_and_containment():
    notch = [(0, 0), (4, 0), (4, 4), (2, 1), (0, 4)]  # 위가 파인 오목 다각형
    inside_notch = [(1.9, 3.0), (2.1, 3.0), (2.1, 3.2), (1.9, 3.2)]
    assert fj.polygon_gap(notch, inside_notch) > 0.0
    tiny = [(1.0, 0.2), (1.1, 0.2), (1.1, 0.3), (1.0, 0.3)]  # 완전히 안
    assert fj.polygon_gap(notch, tiny) == 0.0 and fj.polygon_gap(tiny, notch) == 0.0


# ---- 정한 값의 근거 ----
def test_near_covers_the_pode_fsm_lookahead_and_the_waits_follow_its_timers():
    params = pytest.importorskip("pode_fsm.params").FsmParams()
    # 앞 판정은 앞 경로 0.5 m의 자세에 몸을 놓는다: 앞 끝 0.04를 더한 거리까지 막힘을 본다
    assert fj.NEAR_M >= params.block_lookahead_m + 0.04
    assert fj.BLOCK_MIN_S == params.block_report_s
    assert fj.STAND_SPEED_MPS == params.stopped_speed_mps
    assert fj.STAND_TURN_RPS == params.stopped_turn_rps
    # 상자 때문에 기다림은 섬 1 s + LOCAL_YIELD 기다림 2 s보다 길다
    assert fj.WAIT_MIN_S > params.block_report_s + params.local_wait_s


# ---- 상자 기록: 바뀐 시각과 같은 시각의 자세는 상자가 있는 쪽 ----
def test_a_pose_at_the_exact_add_or_remove_time_counts_as_box_present():
    timeline = fj._Timeline([[5.0, {"obstacle_1": SPEC}], [60.0, {}]])
    assert not timeline.present("obstacle_1", 4.999)
    assert timeline.present("obstacle_1", 5.0)
    assert timeline.present("obstacle_1", 60.0)
    assert not timeline.present("obstacle_1", 60.001)


# ---- 상자 옆 다리 판정 ----
def why(out) -> str:
    return " | ".join(out["invalid"])


def leg(truth, states=(), boxes=None, result="success", end_t=None, first_state="MOVING"):
    boxes = [[5.0, {"obstacle_1": SPEC}], [60.0, {}]] if boxes is None else boxes
    return {"result": result, "sim_s": 10.0, "wall_s": 10.0,
            "raw": {"truth": [list(p) for p in truth],
                    "states": [[truth[0][0], first_state]] + [list(s) for s in states],
                    "boxes": boxes, "path": PATH,
                    "end_t": truth[-1][0] if end_t is None else end_t}}


def drive(t0, y0, y1, step=0.01, dt=0.1, x=1.61):
    """(t0, y0)에서 남쪽으로 step/dt m/s로 y1까지."""
    out, t, y = [], t0, y0
    while y >= y1 - 1e-9:
        out.append((round(t, 3), x, round(y, 4), SOUTH))
        t, y = t + dt, y - step
    return out


def stand(t0, t1, y, dt=0.1, x=1.61):
    n = int(round((t1 - t0) / dt))
    return [(round(t0 + i * dt, 3), x, y, SOUTH) for i in range(n + 1)]


def long_waits(out):
    return [w for w in out["waits"] if w["s"] >= fj.WAIT_MIN_S]


def test_standing_near_the_box_until_it_is_removed_is_a_box_wait():
    truth = drive(10.0, 0.95, 0.90) + stand(10.6, 61.0, 0.89) + drive(61.1, 0.88, 0.60)
    out = fj.judge_leg(leg(truth, [(12.0, "RECOVERING"), (16.0, "BLOCKED"), (62.0, "MOVING")]),
                       BODY)
    assert out["valid"] and out["box_at_approach"] and out["min_gap_present_m"] > 0.0
    assert out["box_wait"] is True and out["passed_while_present"] is False
    [wait] = long_waits(out)
    assert wait["t0"] <= 12.0 and wait["t1"] == pytest.approx(60.0)
    assert {"RECOVERING", "BLOCKED"} <= set(wait["states"]) and wait["xy0"][0] == 1.61


def test_a_short_recovery_is_not_a_box_wait():
    truth = drive(10.0, 0.95, 0.90) + stand(10.6, 12.6, 0.89) + drive(12.7, 0.88, 0.60)
    out = fj.judge_leg(leg(truth, [(10.6, "RECOVERING"), (12.6, "MOVING")]), BODY)
    assert long_waits(out) == [] and out["box_wait"] is False
    assert out["passed_while_present"] is True  # 상자가 있는 동안 옆을 지나갔다


def test_waiting_after_passing_the_box_while_it_is_there_is_not_a_box_wait():
    truth = drive(10.0, 0.95, 0.60) + stand(13.6, 30.0, 0.59)
    out = fj.judge_leg(leg(truth), BODY)
    # 12-07 앞보기 하한 0(Codex 1회차 지적 1): 상자를 이미 지난 뒤에 선 것은 상자 때문에 기다림이 아니다
    assert out["waits"] == [] and out["passed_while_present"] is True and out["box_wait"] is False


def test_a_state_active_before_the_robot_comes_near_counts_once_it_is_near():
    """RECOVERING으로 바뀐 것은 멀리서였고, 로봇이 그 상태로 상자 옆에 들어와 선다."""
    truth = drive(10.0, 1.60, 1.00) + stand(16.1, 26.0, 0.99)
    out = fj.judge_leg(leg(truth, first_state="RECOVERING"), BODY)
    [wait] = long_waits(out)
    assert wait["states"] == ["RECOVERING"] and out["box_wait"] is True


def test_states_far_from_the_box_or_after_it_is_gone_make_no_wait():
    truth = drive(10.0, 2.00, 1.95) + stand(10.6, 20.0, 1.94)  # 1 m 넘게 멀다
    assert fj.judge_leg(leg(truth, [(11.0, "BLOCKED")]), BODY)["waits"] == []
    late = drive(70.0, 0.95, 0.90) + stand(70.6, 80.0, 0.89)
    assert fj.judge_leg(leg(late, [(71.0, "BLOCKED")]), BODY)["waits"] == []


def test_a_leg_that_reaches_the_box_after_it_is_gone_is_invalid():
    out = fj.judge_leg(leg(drive(70.0, 0.95, 0.60)), BODY)
    assert not out["valid"] and "box gone" in why(out)


def test_a_leg_without_the_box_a_path_or_never_near_it_is_invalid():
    assert "no box" in why(fj.judge_leg(leg(drive(10, 0.95, 0.6), boxes=[]), BODY))
    no_path = leg(drive(10, 0.95, 0.6))
    del no_path["raw"]["path"]
    assert "no path" in why(fj.judge_leg(no_path, BODY))
    far = [(10.0, 0.30, 0.20, 0.0), (20.0, 0.50, 0.20, 0.0)]
    assert "never near" in why(fj.judge_leg(leg(far), BODY))


def test_contact_while_present_gives_zero_gap():
    truth = [(10.0, 1.63, 0.95, SOUTH), (11.0, 1.63, 0.80, SOUTH)]
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED"), BODY)
    assert out["min_gap_present_m"] == 0.0


def test_the_last_pose_at_the_remove_time_still_counts_for_contact():
    truth = [(50.0, 1.63, 1.00, SOUTH), (60.0, 1.63, 0.80, SOUTH), (60.1, 1.63, 0.70, SOUTH)]
    assert fj.judge_leg(leg(truth), BODY)["min_gap_present_m"] == 0.0


def test_a_failure_after_a_blocked_wait_counts_even_when_the_box_is_gone_by_then():
    """상자에 오래 막혔다가 상자가 치워진 뒤 시간 초과: 진짜 실패이고 버리지 않는다."""
    truth = drive(10.0, 0.95, 0.90) + stand(10.6, 80.0, 0.89)
    out = fj.judge_leg(leg(truth, [(12.0, "BLOCKED")], result="timeout"), BODY)
    assert out["valid"] and out["blocked"] and out["box_failure"] is True


def test_a_failure_beside_the_box_without_a_wait_counts():
    truth = [(10.0, 1.61, 0.95, SOUTH), (10.2, 1.61, 0.90, SOUTH)]
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED"), BODY)
    assert out["valid"] and not out["blocked"] and out["box_failure"] is True


def test_a_failure_away_from_the_box_with_no_wait_makes_the_run_invalid():
    truth = drive(10.0, 0.95, 0.60, step=0.05) + [(20.0, 0.50, 0.30, SOUTH)]
    out = fj.judge_leg(leg(truth, result="NOT_ACCEPTED"), BODY)
    assert out["box_failure"] is False and not out["valid"] and "failure away" in why(out)


def test_the_end_pose_is_the_last_sample_at_or_before_the_result():
    """drive_check는 결과 뒤 0.3 s 더 받는다. 그 뒤 표본으로 끝 자세를 정하지 않는다."""
    truth = [(10.0, 1.61, 0.95, SOUTH), (10.2, 1.61, 0.90, SOUTH), (10.5, 0.50, 0.30, SOUTH)]
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED", end_t=10.2), BODY)
    assert out["box_failure"] is True and out["valid"]


def test_a_slow_leg_is_invalid():
    record = leg(drive(10, 0.95, 0.90))
    record["wall_s"] = 12.0  # 실시간 비 0.83
    assert "real time" in why(fj.judge_leg(record, BODY))


# ---- 칸 B 사건 수 ----
def test_local_yield_counts_episodes_per_robot_not_phase_rows():
    rows = [
        ("1.0", "INFO", "pode1", "LOCAL_YIELD", "stops 2 s for something"),
        ("3.0", "INFO", "pode1", "LOCAL_YIELD", "backs 0.10 m, then stops"),
        ("4.0", "INFO", "pode2", "LOCAL_YIELD", "stops 2 s for something"),
        ("6.0", "INFO", "pode1", "LOCAL_YIELD", "ends MOVING after 5 s"),
        ("9.0", "INFO", "pode1", "LOCAL_YIELD", "stops 2 s for something"),
        ("9.5", "INFO", "pode1", "BLOCKED_WAIT", "stands before something on the way to O"),
        ("9.6", "INFO", "pode2", "GOAL_RETRY", "x"),
    ]
    assert fj.count_events(rows) == {"LOCAL_YIELD": 3, "BLOCKED_WAIT": 1}


def test_count_events_reads_events_csv(tmp_path):
    path = tmp_path / "events.csv"
    path.write_text("time_s,level,source,code,detail\n"
                    "1.0,INFO,pode1,LOCAL_YIELD,\"stops 2 s for x, y\"\n"
                    "2.0,INFO,pode1,LOCAL_YIELD,ends IDLE after 1 s\n", encoding="utf-8")
    assert fj.count_events_csv(path) == {"LOCAL_YIELD": 1, "BLOCKED_WAIT": 0}


# ---- 12-07 판 전 고침: README 4.1절 결함 1 ~ 4 ----
def test_samples_after_the_result_do_not_make_a_wait_or_a_pass():
    """drive_check는 결과 뒤 0.3 s를 더 받는다. 그 표본으로 기다림을 늘리거나 지남을 만들지 않는다."""
    truth = drive(10.0, 0.95, 0.90) + stand(10.6, 12.2, 0.89)
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED", end_t=11.8), BODY)
    assert out["blocked"] is False and all(w["t1"] <= 11.8 for w in out["waits"])
    beyond = [(10.0, 1.61, 0.95, SOUTH), (10.2, 1.61, 0.90, SOUTH), (10.4, 1.61, 0.60, SOUTH)]
    out = fj.judge_leg(leg(beyond, result="NAV_ABORTED", end_t=10.2), BODY)
    assert out["passed_while_present"] is False


def test_a_stop_in_the_near_band_with_the_box_beyond_the_lookahead_along_the_path_is_no_wait():
    """README 예: 급행 (1.20, 0.89)에서 동쪽을 보고 서면 몸-상자 틈 약 0.435 m(띠 안)이지만
    경로를 따라 상자까지 약 0.574 m(앞보기 0.5 m 밖)."""
    truth = [(t, x, y, 0.0) for t, x, y, _ in stand(10.0, 20.0, 0.89, x=1.20)]
    assert fj.body_box_gap((1.20, 0.89, 0.0), BODY, BOX) == pytest.approx(0.435, abs=0.01)
    assert fj._along(PATH, (BOX["x"], BOX["y"])) == pytest.approx(0.574, abs=0.001)
    out = fj.judge_leg(leg(truth), BODY)
    assert out["waits"] == [] and out["box_wait"] is False


def test_the_lookahead_matches_pode_fsm():
    params = pytest.importorskip("pode_fsm.params").FsmParams()
    assert fj.LOOKAHEAD_M == params.block_lookahead_m


def test_states_with_the_same_time_keep_the_order_received():
    truth = drive(10.0, 0.99, 0.70, step=0.01)  # 0.1 m/s로 가므로 서지 않는다
    out = fj.judge_leg(leg(truth, [(10.5, "RECOVERING"), (10.5, "MOVING")]), BODY)
    assert out["waits"] == []


def test_moving_back_and_forth_to_the_same_place_is_not_standing():
    ys = [0.89, 0.87, 0.85, 0.87, 0.89]  # 0.5 s 주기, 창 양 끝은 같은 자리, 속도 0.2 m/s
    truth = [(round(10.0 + 0.1 * i, 3), 1.61, ys[i % 5], SOUTH) for i in range(80)]
    out = fj.judge_leg(leg(truth), BODY)
    assert out["waits"] == [] and out["box_wait"] is False


# ---- 12-07 Codex 1회차 지적 1 ~ 3 ----
def _east_leg(x):
    """상자 (1.0, 0.5), 경로 (0,0.5)->(2,0.5) 위에서 동쪽을 보고 선 로봇 x. 상자 중심의 경로 위 자리 1.0."""
    box = [1.0, 0.5, 0.0, 0.08, 0.08]
    truth = [(round(10.0 + 0.1 * i, 3), x, 0.5, 0.0) for i in range(101)]
    record = leg(truth, boxes=[[5.0, {"obstacle_1": box}], [60.0, {}]])
    record["raw"]["path"] = [[0.0, 0.5], [2.0, 0.5]]
    return fj.judge_leg(record, BODY)


def test_the_lookahead_includes_exactly_half_a_metre_and_the_box_beside_the_robot():
    assert len(_east_leg(0.5)["waits"]) == 1  # 차이 정확히 0.5 m
    assert len(_east_leg(1.0)["waits"]) == 1  # 차이 0, 상자 바로 옆
    assert _east_leg(0.49)["waits"] == []  # 0.51 m


def test_a_stop_after_passing_the_box_is_not_a_wait():
    assert _east_leg(1.2)["waits"] == []  # 차이 -0.2 m


def test_the_stand_window_is_exactly_the_window_length_with_sparse_samples():
    truth = [(0.0, 0.0, 0.0, 0.0), (1.4, 0.0, 0.0, 0.0), (1.5, 0.02, 0.0, 0.0)]
    # 마지막 0.5 s의 속도 0.04 m/s: 서 있지 않다(0.02 / 1.5로 재면 선 것으로 오판)
    assert fj._standing(truth, 2) is False
    assert fj._standing([(0.0, 0.0, 0.0, 0.0), (1.4, 0.0, 0.0, 0.0), (1.5, 0.0, 0.0, 0.0)], 2)


def test_contact_in_the_samples_after_the_result_still_gives_zero_gap():
    truth = [(10.0, 1.61, 0.95, SOUTH), (10.2, 1.61, 0.90, SOUTH), (10.4, 1.63, 0.80, SOUTH)]
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED", end_t=10.2), BODY)
    assert out["min_gap_present_m"] == 0.0
