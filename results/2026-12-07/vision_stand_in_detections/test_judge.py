"""judge.py 판정을 가짜 기록으로 본다(ROS 없음). python3 -m pytest -q test_judge.py"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import judge as jd  # noqa: E402

BOX = {"type": "box", "x": 1.0, "y": 0.0, "yaw": 0.0, "sx": 0.08, "sy": 0.08}


def record(kinds, *, start=0.0, rate=5.0, rtf=1.0, det_rate=10.0, det_until=None,
           robot_x=0.80, shapes=(BOX,), kill_t=None):
    """kinds: BLOCKED(막은 점 있음) RobotState의 종류를 차례로. 앞에 MOVING 5개를 둔다."""
    states = [{"t": start + i / rate, "stamp": 100.0 + rtf * i / rate, "state": "MOVING",
               "kind": "", "seen": False} for i in range(5)]
    for k, kind in enumerate(kinds, start=5):
        states.append({"t": start + k / rate, "stamp": 100.0 + rtf * k / rate,
                       "state": "BLOCKED", "kind": kind, "seen": True})
    end = states[-1]["t"]
    det_end = end if det_until is None else det_until
    n = int((det_end - start) * det_rate) + 1 if det_rate else 0
    detections = [{"t": start + i / det_rate, "kinds": ["object"]} for i in range(n)]
    truth = [{"t": s["t"], "x": robot_x, "y": 0.0, "yaw": 0.0} for s in states]
    return {"states": states, "detections": detections, "truth": truth,
            "shapes": list(shapes), "kill_t": kill_t}


def failed(result):
    return [c["name"] for c in result["checks"] if not c["ok"]]


def test_a_box_blocked_run_reporting_object_passes():
    result = jd.judge(record(["object"] * 30), "object")
    assert result["verdict"] == "PASS", failed(result)
    assert jd.summary_line(result).startswith("VERDICT object PASS")


def test_too_few_blocked_reports_fail():
    assert failed(jd.judge(record(["object"] * 24), "object")) == ["blocked_with_point"]


def test_the_object_share_must_reach_95_percent():
    assert jd.judge(record(["unknown"] + ["object"] * 29), "object")["verdict"] == "PASS"
    result = jd.judge(record(["unknown"] * 2 + ["object"] * 28), "object")
    assert failed(result) == ["ratio_object"]


def test_a_wrong_kind_fails_even_once():
    result = jd.judge(record(["person"] + ["object"] * 39), "object")
    assert failed(result) == ["wrong_kind"]


def test_the_person_case_expects_person():
    assert jd.judge(record(["person"] * 30), "person")["verdict"] == "PASS"
    assert "ratio_person" in failed(jd.judge(record(["object"] * 30), "person"))


def test_contact_fails():
    # 몸 앞 끝 0.040 + 반 상자 0.04: 중심 거리 0.083이면 틈 0.003
    result = jd.judge(record(["object"] * 30, robot_x=1.0 - 0.083), "object")
    assert failed(result) == ["contact_gap_m"]
    near_ok = jd.judge(record(["object"] * 30, robot_x=1.0 - 0.086), "object")
    assert near_ok["verdict"] == "PASS"


def test_contact_with_a_cylinder():
    cyl = {"type": "cylinder", "x": 1.0, "y": 0.0, "r": 0.04}
    assert jd.judge(record(["person"] * 30, shapes=[cyl], robot_x=0.90), "person")["verdict"] == "PASS"
    result = jd.judge(record(["person"] * 30, shapes=[cyl], robot_x=0.92), "person")
    assert failed(result) == ["contact_gap_m"]


def test_slow_detections_fail_when_on():
    assert failed(jd.judge(record(["object"] * 30, det_rate=5.0), "object")) == ["detection_hz"]


def test_the_off_case_needs_all_unknown_and_no_detections():
    assert jd.judge(record(["unknown"] * 30, det_rate=0), "off")["verdict"] == "PASS"
    assert failed(jd.judge(record(["object"] + ["unknown"] * 39, det_rate=0), "off")) == [
        "ratio_unknown", "wrong_kind"]
    assert failed(jd.judge(record(["unknown"] * 30), "off")) == ["detection_messages"]


def test_a_low_real_time_factor_makes_the_run_invalid():
    result = jd.judge(record(["object"] * 30, rtf=0.8), "object")
    assert result["verdict"] == "INVALID"


def _stop(kinds_before, kinds_after, kill_offset=0.05, det_until_offset=0.0):
    n = 5 + len(kinds_before)
    kill_t = (n - 1) / 5.0 + kill_offset
    rec = record(kinds_before + kinds_after, det_until=kill_t + det_until_offset, kill_t=kill_t)
    return rec


def test_stop_passes_when_unknown_comes_within_the_bound():
    # 종료 0.05 s 뒤부터 0.2 s 간격: 넷째(0.75 s)는 한도 0.8 s 안
    rec = _stop(["object"] * 30, ["object"] * 3 + ["unknown"] * 12)
    result = jd.judge(rec, "stop")
    assert result["verdict"] == "PASS", failed(result)
    delay = next(c for c in result["checks"] if c["name"] == "unknown_delay_s")
    assert delay["value"] == pytest.approx(0.75) and delay["bar"] == "<= 0.800"


def test_stop_fails_when_unknown_comes_late_or_object_comes_back():
    late = jd.judge(_stop(["object"] * 30, ["object"] * 4 + ["unknown"] * 12), "stop")
    assert failed(late) == ["unknown_delay_s"]
    back = jd.judge(_stop(["object"] * 30, ["unknown"] * 5 + ["object"] + ["unknown"] * 6), "stop")
    assert failed(back) == ["not_unknown_after_first_unknown"]
    never = jd.judge(_stop(["object"] * 30, ["object"] * 12), "stop")
    assert set(failed(never)) == {"unknown_delay_s", "not_unknown_after_first_unknown"}


def test_stop_needs_blocked_reports_after_the_stop_and_silence_from_the_stand_in():
    short = jd.judge(_stop(["object"] * 30, ["unknown"] * 9), "stop")
    assert failed(short) == ["blocked_with_point_after_stop"]
    talking = jd.judge(_stop(["object"] * 30, ["unknown"] * 12, det_until_offset=1.0), "stop")
    assert failed(talking) == ["detections_after_stop"]


def test_stop_without_a_kill_time_is_a_usage_error():
    with pytest.raises(ValueError, match="kill_t"):
        jd.judge(record(["object"] * 30), "stop")


def test_rtf_comes_from_the_state_stamps():
    rec = record(["object"] * 30, rtf=0.95)
    assert jd.rtf_of(rec["states"]) == pytest.approx(0.95)


def test_the_footprint_matches_the_peer_obstacles_body():
    body = pytest.importorskip("pode_peer_obstacles.body")
    assert jd.FOOTPRINT == body.FOOTPRINT


def test_poly_gap_basics():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert jd.poly_gap(sq, [(2, 0), (3, 0), (3, 1), (2, 1)]) == pytest.approx(1.0)
    assert jd.poly_gap(sq, [(0.5, 0.5), (3, 0.5), (3, 0.6)]) == 0.0
    assert math.isclose(jd.shape_gap(sq, {"type": "cylinder", "x": 3.0, "y": 0.5, "r": 0.5}), 1.5)


def test_a_gap_in_the_detections_fails_even_if_the_average_is_high():
    rec = record(["object"] * 30, det_rate=20.0)
    rec["detections"] = [d for d in rec["detections"] if not 3.0 < d["t"] < 3.5]
    assert failed(jd.judge(rec, "object")) == ["detection_max_gap_s"]


def test_contact_counts_only_while_the_shape_is_placed():
    rec = record(["object"] * 30)
    rec["truth"].insert(0, {"t": -1.0, "x": 1.0, "y": 0.0, "yaw": 0.0})  # 놓이기 전 그 자리
    rec["shapes"][0] = {**BOX, "since": 0.0}
    assert jd.judge(rec, "object")["verdict"] == "PASS"


def test_the_stop_bound_uses_the_wall_state_timer():
    # 상태 타이머는 steady clock: RTF가 1보다 크면 stale 0.5 s(벽시계 쪽이 더 김)를 쓴다
    rec = _stop(["object"] * 30, ["object"] * 3 + ["unknown"] * 12)
    for s in rec["states"]:
        s["stamp"] = 100.0 + 1.2 * (s["t"] - rec["states"][0]["t"])
    delay = next(c for c in jd.judge(rec, "stop")["checks"] if c["name"] == "unknown_delay_s")
    assert delay["bar"] == "<= 0.800"


def test_the_stop_bound_does_not_grow_when_the_sim_runs_slow():
    # pode_fsm은 끊김을 단조 시계(time.monotonic)로 잰다: RTF 0.9여도 한도는 0.8 s 그대로
    rec = _stop(["object"] * 30, ["object"] * 3 + ["unknown"] * 12)
    for s in rec["states"]:
        s["stamp"] = 100.0 + 0.9 * (s["t"] - rec["states"][0]["t"])
    delay = next(c for c in jd.judge(rec, "stop")["checks"] if c["name"] == "unknown_delay_s")
    assert delay["bar"] == "<= 0.800"


def test_detections_that_stop_before_the_blocked_window_ends_fail():
    rec = record(["object"] * 30, det_rate=20.0, det_until=5.0)  # BLOCKED는 7.8 s까지
    assert failed(jd.judge(rec, "object")) == ["detection_max_gap_s"]


def test_a_gap_before_the_blocked_window_still_fails():
    rec = record(["object"] * 30, det_rate=20.0)  # BLOCKED는 1.0 s부터
    rec["detections"] = [d for d in rec["detections"] if not 0.2 < d["t"] < 0.7]
    assert failed(jd.judge(rec, "object")) == ["detection_max_gap_s"]
