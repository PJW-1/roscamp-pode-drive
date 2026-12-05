"""발자국 막힘 판정 Gazebo 칸 판정 도구: 몸-상자 틈, 상자 옆 상태 · 실패, 사건 수. ROS 없이 돈다."""
import math

import pytest
from fleet_gz_sim import footprint_judge as fj

# 몸: 앞 0.04, 뒤 0.08, 반폭 0.056인 사각형(시험용). 실제 판정은 nav2_params 다각형을 쓴다
BODY = [(0.04, -0.056), (0.04, 0.056), (-0.08, 0.056), (-0.08, -0.056)]
BOX = {"x": 1.715, "y": 0.746, "yaw": math.pi / 2, "sx": 0.08, "sy": 0.08}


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
    pose = (1.63, 0.746 - 0.080, -math.pi / 2)  # 남쪽을 보고 상자를 0.08 지남: 뒤 0.08이 상자 쪽
    assert math.dist(pose[:2], (BOX["x"], BOX["y"])) > 0.096
    assert fj.body_box_gap(pose, BODY, BOX) == 0.0


def test_gap_handles_a_concave_polygon_and_containment():
    notch = [(0, 0), (4, 0), (4, 4), (2, 1), (0, 4)]  # 위가 파인 오목 다각형
    inside_notch = [(1.9, 3.0), (2.1, 3.0), (2.1, 3.2), (1.9, 3.2)]
    assert fj.polygon_gap(notch, inside_notch) > 0.0
    tiny = [(1.0, 0.2), (1.1, 0.2), (1.1, 0.3), (1.0, 0.3)]  # 완전히 안
    assert fj.polygon_gap(notch, tiny) == 0.0 and fj.polygon_gap(tiny, notch) == 0.0


# ---- 상자 옆 다리 판정 ----
def why(out) -> str:
    return " | ".join(out["invalid"])


def leg(truth, states=(), boxes=None, result="success", end_t=None):
    boxes = [[5.0, {"obstacle_1": [BOX["x"], BOX["y"], BOX["yaw"], 0.08, 0.08]}], [60.0, {}]] \
        if boxes is None else boxes
    return {"result": result, "sim_s": 10.0, "wall_s": 10.0,
            "raw": {"truth": [list(p) for p in truth], "states": [list(s) for s in states],
                    "boxes": boxes, "end_t": truth[-1][0] if end_t is None else end_t}}


def southward(t0, y0, y1, step=0.01, dt=0.1):
    out, t, y = [], t0, y0
    while y >= y1:
        out.append((round(t, 3), 1.61, round(y, 4), -math.pi / 2))
        t, y = t + dt, y - step
    return out


def test_a_leg_that_stops_beside_the_box_while_it_is_there_is_valid_and_counted():
    truth = southward(10.0, 0.95, 0.90) + [(40.0, 1.61, 0.90, -math.pi / 2)]
    states = [(12.0, "RECOVERING", 1.61, 0.90, -math.pi / 2),
              (16.0, "BLOCKED", 1.61, 0.90, -math.pi / 2)]
    out = fj.judge_leg(leg(truth, states), BODY)
    assert out["valid"] and out["box_at_approach"]
    assert out["min_gap_present_m"] > 0.0
    assert [s["state"] for s in out["near_states"]] == ["RECOVERING", "BLOCKED"]
    assert out["near_states"][0]["t"] == 12.0 and out["near_states"][0]["xy"] == [1.61, 0.9]
    assert out["near_failure"] is False


def test_states_far_from_the_box_or_after_it_is_gone_do_not_count():
    truth = southward(10.0, 1.40, 0.90)
    states = [(10.0, "RECOVERING", 1.61, 1.40, -math.pi / 2),   # 멀다
              (70.0, "BLOCKED", 1.61, 0.90, -math.pi / 2)]      # 상자가 치워진 뒤
    out = fj.judge_leg(leg(truth, states), BODY)
    assert out["near_states"] == []


def test_a_leg_that_reaches_the_box_after_it_is_gone_is_invalid():
    truth = southward(70.0, 0.95, 0.60)
    out = fj.judge_leg(leg(truth), BODY)
    assert not out["valid"] and "box gone" in why(out)


def test_a_leg_without_the_box_or_never_near_it_is_invalid():
    assert "no box" in why(fj.judge_leg(leg(southward(10, 0.95, 0.6), boxes=[]), BODY))
    far = [(10.0, 0.30, 0.65, 0.0), (20.0, 0.50, 0.65, 0.0)]
    assert "never near" in why(fj.judge_leg(leg(far), BODY))


def test_contact_while_present_gives_zero_gap():
    truth = [(10.0, 1.63, 0.95, -math.pi / 2), (11.0, 1.63, 0.80, -math.pi / 2)]
    out = fj.judge_leg(leg(truth, result="NAV_ABORTED"), BODY)
    assert out["min_gap_present_m"] == 0.0


def test_a_failure_counts_near_only_beside_the_box_while_it_is_there():
    near = fj.judge_leg(leg(southward(10, 0.95, 0.90), result="NAV_ABORTED"), BODY)
    assert near["valid"] and near["near_failure"] is True
    far_end = southward(10, 0.95, 0.90) + [(30.0, 1.61, 1.40, -math.pi / 2)]
    far = fj.judge_leg(leg(far_end, result="timeout"), BODY)
    assert far["near_failure"] is False and not far["valid"] and "failure away" in why(far)
    late = southward(10, 0.95, 0.90) + [(70.0, 1.61, 0.90, -math.pi / 2)]
    gone = fj.judge_leg(leg(late, result="NAV_ABORTED"), BODY)
    assert gone["near_failure"] is False and not gone["valid"]


def test_a_slow_leg_is_invalid():
    record = leg(southward(10, 0.95, 0.90))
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
