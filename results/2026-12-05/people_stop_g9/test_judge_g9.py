"""judge_g9 · place_box 가짜 입력 시험(ROS 없이).
  PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider results/2026-12-05/people_stop_g9/test_judge_g9.py
"""
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for extra in (HERE, ROOT / "pc" / "fleet_core", ROOT / "sim" / "fleet_gz_sim"):
    sys.path.insert(0, str(extra))
import judge_g9 as jg  # noqa: E402
import place_box as pb  # noqa: E402

BOX = {"mode": "start", "name": "g9_box", "x": 0.952, "y": 0.595,
       "yaw": math.atan2(-0.075, 1.155), "size_m": [0.08, 0.08, 0.25],
       "sim_t_call": 4.9, "sim_t": 5.0, "robot_box_m_after": 0.463}
O_IN = (0.49, 0.625)
W = (1.86, 0.495)
HZ = 20
SPEED = 0.12


def toward_box(front_gap):
    """O_IN → 상자 선 위에서 몸 앞면(local 발자국 0.04)과 상자 서쪽 면 사이가 front_gap인 점."""
    ux, uy = math.cos(BOX["yaw"]), math.sin(BOX["yaw"])
    back = 0.04 + 0.04 + front_gap
    return (BOX["x"] - ux * back, BOX["y"] - uy * back)


def drive(points, t0, heading=None):
    """점을 SPEED로 이어 달린 truth 표본(20 Hz). heading을 주면 그 방향을 본 채로 간다(후진)."""
    rows, t = [], t0
    for a, b in zip(points, points[1:]):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if heading is None else heading
        n = max(1, round(math.dist(a, b) / SPEED * HZ))
        for i in range(n):
            f = i / n
            rows.append({"t": round(t, 4), "x": a[0] + f * (b[0] - a[0]),
                         "y": a[1] + f * (b[1] - a[1]), "yaw": yaw})
            t += 1 / HZ
    rows.append({"t": round(t, 4), "x": points[-1][0], "y": points[-1][1], "yaw": rows[-1]["yaw"]})
    return rows


def stand(xy, yaw, t0, t1):
    return [{"t": round(t0 + i / HZ, 4), "x": xy[0], "y": xy[1], "yaw": yaw}
            for i in range(round((t1 - t0) * HZ))]


def after(rows):
    return rows[-1]["t"] + 1 / HZ


def event(t, code, detail):
    return {"t": t, "out": "EventOut", "level": "INFO", "code": code, "detail": detail,
            "robot": "pode1"}


def state(t, xy, s="MOVING"):
    return {"t": t, "in": "on_robot_state", "args": ["pode1", xy[0], xy[1], 0.0, s, 90.0]}


def waits_5hz(t0, t1):
    return [{"t": round(t0 + i / 5, 3), "v": False} for i in range(int((t1 - t0) * 5) + 1)]


def write_run(tmp, name, truth, fleet, box=BOX, waits=None, end_state=True):
    """end_state: 관제 기록 끝에 truth 끝 시각의 상태를 하나 더해 판 끝을 맞춘다. people_wait는 기본 5 Hz."""
    run = tmp / name
    run.mkdir()
    head = {"recorded": True, "robots": ["pode1"]}
    last = truth[-1]
    if end_state:
        fleet = [*fleet, state(last["t"], (last["x"], last["y"]), "IDLE")]
    (run / "fleet_record.jsonl").write_text(
        "".join(json.dumps(x) + "\n" for x in [head, *fleet]), encoding="utf-8")
    (run / "box_placed.json").write_text(json.dumps(box), encoding="utf-8")
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in truth),
                                     encoding="utf-8")
    waits = waits_5hz(truth[0]["t"], last["t"]) if waits is None else waits
    (run / "people_wait.jsonl").write_text("".join(json.dumps(w) + "\n" for w in waits),
                                           encoding="utf-8")
    return run


SOUTH_WAY = [(0.49, 0.50), (0.64, 0.24), (1.66, 0.15), (1.86, 0.30), W]


def good_run(tmp, name="run_1", front_gap=0.12, reroute_after=14.0, way=None, box=BOX,
             goal="W", approach=None, reroute_at=None):
    """O_IN에 서 있다가 10 s에 출발, 상자 앞에서 서고, reroute_after 뒤 REROUTE, 0.2 m 물러나 남쪽으로 W.
    approach: O_IN과 정지 자리 사이에 거칠 점. reroute_at: REROUTE 절대 시각(주면 reroute_after 대신)."""
    stop_xy, back_xy = toward_box(front_gap), toward_box(front_gap + 0.2)
    yaw0 = BOX["yaw"]
    truth = stand(O_IN, yaw0, 0.0, 10.0) + drive([O_IN, *(approach or []), stop_xy], 10.0)
    for r in truth[-1:]:
        r["yaw"] = yaw0
    stop_t = truth[-1]["t"]
    t_re = reroute_at if reroute_at is not None else stop_t + reroute_after
    truth += stand(stop_xy, yaw0, after(truth), stop_t + reroute_after + 3.0)
    truth += drive([stop_xy, back_xy], after(truth), heading=yaw0)
    truth += drive([back_xy, *(way or SOUTH_WAY)], after(truth))
    fleet = [state(6.0, O_IN, "IDLE"), state(stop_t + 3.0, stop_xy, "BLOCKED"),
             event(t_re, "ZONE_MARKED_BLOCKED",
                   "O_IN->M_E at (0.95, 0.60) in HALL, tried again in 60 s"),
             event(t_re, "REROUTE", f"another way to {goal}")]
    return write_run(tmp, name, truth, fleet, box=box)


def test_a_clean_run_passes_with_the_numbers_of_the_scene(tmp_path):
    row = jg.judge_run(good_run(tmp_path))
    assert row["valid"] and row["pass"], row
    assert row["contacts"] == 0 and row["box_min_m"] == pytest.approx(0.12, abs=0.01)
    assert row["reroute_s"] == pytest.approx(14.0, abs=0.3)
    assert row["goal"] == "W" and row["reroute_goal"] == "W" and row["goal_is_order_goal"]
    assert row["arrive_t"] is not None
    assert row["passed_box"] is False and row["passed_before"] is False
    assert row["south_min_y"] < 0.364
    assert row["mark"].startswith("O_IN->M_E") and row["blocked_t"] >= row["stop_t"]
    assert row["contact_from_t"] == 4.9 and row["robot_box_m_after"] == 0.463


def test_a_body_that_touches_the_box_counts_one_contact(tmp_path):
    row = jg.judge_run(good_run(tmp_path, front_gap=-0.01))
    assert row["contacts"] == 1 and row["box_min_m"] == 0.0
    assert not row["pass"] and "contacts 1" in row["fails"]


def test_just_under_the_contact_distance_is_a_contact_and_just_over_is_not(tmp_path):
    assert jg.judge_run(good_run(tmp_path, "a", front_gap=0.0049))["contacts"] == 1
    assert jg.judge_run(good_run(tmp_path, "b", front_gap=0.0051))["contacts"] == 0


def test_a_reroute_later_than_20_s_after_the_stop_fails(tmp_path):
    row = jg.judge_run(good_run(tmp_path, reroute_after=21.0))
    assert row["reroute_s"] == pytest.approx(21.0, abs=0.3) and not row["pass"]
    assert any("> 20 s" in f for f in row["fails"])


def test_twenty_s_is_compared_before_rounding(tmp_path):
    stop_t = jg.judge_run(good_run(tmp_path, "probe"))["stop_t"]
    row = jg.judge_run(good_run(tmp_path, reroute_after=21.0, reroute_at=stop_t + 20.004))
    assert row["reroute_s"] == 20.0 and not row["pass"]
    assert any("> 20 s" in f for f in row["fails"])


def test_going_on_past_the_box_after_the_reroute_is_not_another_way(tmp_path):
    past = [(0.952, 0.70), (1.30, 0.62), (1.645, 0.55), (1.66, 0.15), (1.86, 0.30), W]
    row = jg.judge_run(good_run(tmp_path, way=past))
    assert row["passed_box"] is True and not row["pass"]


def test_crossing_the_box_x_north_of_the_corridor_band_is_not_another_way(tmp_path):
    north = [(0.60, 0.80), (1.70, 0.80), (1.86, 0.30), W]
    row = jg.judge_run(good_run(tmp_path, way=north))
    assert row["passed_box"] is True and not row["pass"]


def test_having_gone_past_the_box_before_the_reroute_fails(tmp_path):
    row = jg.judge_run(good_run(tmp_path, approach=[(1.05, 0.70), (0.70, 0.62)]))
    assert row["passed_before"] is True and not row["pass"]
    assert "went past the box in the middle corridor before REROUTE" in row["fails"]


def test_a_reroute_to_another_goal_is_written_down_but_not_failed(tmp_path):
    row = jg.judge_run(good_run(tmp_path, goal="Q2"))
    assert row["reroute_goal"] == "Q2" and row["goal_is_order_goal"] is False and row["pass"], row


def test_arrival_is_judged_at_the_order_goal_not_at_the_reroute_text(tmp_path):
    to_q2 = [(0.49, 0.50), (0.64, 0.24), (1.66, 0.15)]  # Q2에서 끝나고 W에는 가지 않는다
    row = jg.judge_run(good_run(tmp_path, goal="Q2", way=to_q2))
    assert row["goal"] == "W" and row["arrive_t"] is None
    assert "did not reach W after REROUTE" in row["fails"]


def test_not_reaching_the_goal_after_the_reroute_fails(tmp_path):
    row = jg.judge_run(good_run(tmp_path, way=[(0.49, 0.50), (0.64, 0.24)]))
    assert row["arrive_t"] is None and "did not reach W after REROUTE" in row["fails"]


def test_a_robot_that_goes_round_the_box_without_stopping_has_no_stop(tmp_path):
    truth = stand(O_IN, 0.0, 0.0, 10.0) + drive([O_IN, (0.64, 0.24), (1.12, 0.30),
                                                 (1.645, 0.55)], 10.0)
    row = jg.judge_run(write_run(tmp_path, "run_1", truth, [state(6.0, O_IN, "IDLE")]))
    assert row["valid"] and row["stop_t"] is None and row["reroute_s"] is None
    assert row["fails"] == ["no stop in front of the box",
                            "went past the box in the middle corridor before REROUTE"]


def test_a_pause_shorter_than_one_second_is_not_a_stop(tmp_path):
    mid = toward_box(0.25)
    truth = stand(O_IN, BOX["yaw"], 0.0, 10.0) + drive([O_IN, mid], 10.0)
    truth += stand(mid, BOX["yaw"], after(truth), after(truth) + 0.9)
    truth += drive([mid, toward_box(0.12)], after(truth))
    truth += stand(toward_box(0.12), BOX["yaw"], after(truth), after(truth) + 30)
    row = jg.judge_run(write_run(tmp_path, "run_1", truth, [state(6.0, O_IN, "IDLE")]))
    first_still = next(r["t"] for r in truth if r["t"] > 10 and math.dist((r["x"], r["y"]), mid) < 1e-9)
    assert row["stop_t"] is not None and row["stop_t"] > first_still + 1.0


def test_the_first_reroute_after_the_stop_counts_even_after_the_robot_moved(tmp_path):
    stop_t = jg.judge_run(good_run(tmp_path, "probe"))["stop_t"]
    # 정지 자리에서 17 s 서고 물러난 뒤 25 s의 REROUTE도 센다(기준에 0.10 m 제한이 없다)
    row = jg.judge_run(good_run(tmp_path, reroute_after=14.0, reroute_at=stop_t + 25.0))
    assert row["reroute_s"] == pytest.approx(25.0, abs=0.01)
    assert any("> 20 s" in f for f in row["fails"])


def test_a_still_stretch_of_exactly_one_second_is_a_stop():
    xy = toward_box(0.12)
    truth = [(round(k * 0.05, 4), xy[0] - 0.1 + 0.005 * k, xy[1], BOX["yaw"]) for k in range(20)]
    truth += [(round(1.0 + k * 0.05, 4), xy[0], xy[1], BOX["yaw"]) for k in range(21)]
    vel = [(p[0], 0.1) for p in truth[:20]] + [(p[0], 0.0) for p in truth[20:]]
    assert jg.first_stop(truth, vel, BOX, 0.0)[0] == 1.0
    assert jg.first_stop(truth[:-1], vel[:-1], BOX, 0.0) is None  # 0.95 s


def test_the_crossing_y_is_interpolated_at_the_box_x():
    assert jg.crossed_box_x([(0, 0.90, 0.30), (1, 1.00, 0.60)], 0.952, 0.404)  # 0.456
    assert not jg.crossed_box_x([(0, 0.90, 0.30), (1, 1.00, 0.45)], 0.952, 0.404)  # 0.378


def test_a_crossing_segment_that_spans_the_reroute_time_is_checked(tmp_path):
    past = [(0.952, 0.70), (1.30, 0.62), (1.645, 0.55), (1.66, 0.15), (1.86, 0.30), W]
    probe = jg.judge_run(good_run(tmp_path, "probe", way=past))
    rows = jg.read_jsonl(tmp_path / "probe" / "truth.jsonl")
    a, b = next((a, b) for a, b in zip(rows, rows[1:]) if a["t"] > probe["stop_t"]
                and a["x"] < BOX["x"] <= b["x"])
    row = jg.judge_run(good_run(tmp_path, way=past, reroute_at=(a["t"] + b["t"]) / 2))
    assert row["passed_before"] is False and row["passed_box"] is True and not row["pass"]


def test_a_robot_that_moved_before_the_box_was_placed_makes_the_run_invalid(tmp_path):
    late = {**BOX, "sim_t_call": 11.9, "sim_t": 12.0}
    run = good_run(tmp_path, box=late)
    row = jg.judge_run(run)
    assert not row["valid"] and any("before the box" in w for w in row["invalid"])


def test_contacts_count_from_the_call_time_not_the_answer_time(tmp_path):
    touch = toward_box(-0.01)
    truth = stand(touch, BOX["yaw"], 0.0, 5.2) + drive([touch, toward_box(0.3)], 5.2,
                                                       heading=BOX["yaw"])
    truth += stand(toward_box(0.3), BOX["yaw"], after(truth), after(truth) + 5)
    box = {**BOX, "sim_t_call": 4.9, "sim_t": 5.5}
    row = jg.judge_run(write_run(tmp_path, "run_1", truth, [state(1.0, touch, "IDLE")], box=box))
    assert row["contacts"] == 1


def test_a_truth_gap_longer_than_a_tenth_of_a_second_makes_the_run_invalid(tmp_path):
    run = good_run(tmp_path)
    rows = jg.read_jsonl(run / "truth.jsonl")
    kept = [r for r in rows if not 20.0 < r["t"] < 20.12]  # 0.15 s 공백
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in kept), encoding="utf-8")
    row = jg.judge_run(run)
    assert not row["valid"] and any("truth gap" in w for w in row["invalid"])


def test_truth_that_ends_before_the_fleet_record_makes_the_run_invalid(tmp_path):
    run = good_run(tmp_path)
    rows = jg.read_jsonl(run / "truth.jsonl")
    cut = rows[-1]["t"] - 5.0
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows if r["t"] <= cut),
                                     encoding="utf-8")
    assert any("at the end" in w for w in jg.judge_run(run)["invalid"])


def test_truth_that_starts_after_the_box_call_makes_the_run_invalid(tmp_path):
    run = good_run(tmp_path, box={**BOX, "sim_t_call": -1.0})
    assert any("at the start" in w for w in jg.judge_run(run)["invalid"])


def test_a_gap_right_after_the_box_call_makes_the_run_invalid(tmp_path):
    run = good_run(tmp_path)  # sim_t_call 4.9
    rows = jg.read_jsonl(run / "truth.jsonl")
    kept = [r for r in rows if not 4.85 < r["t"] < 5.04]  # 호출 뒤 첫 표본 5.05
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in kept), encoding="utf-8")
    assert any("at the start" in w for w in jg.judge_run(run)["invalid"])


def test_the_window_reaches_the_arrival_when_the_fleet_record_ends_earlier(tmp_path):
    run = good_run(tmp_path)
    rows = jg.read_jsonl(run / "truth.jsonl")
    lines = jg.read_jsonl(run / "fleet_record.jsonl")[:-1]  # 끝 상태를 빼면 관제 기록은 정지 근처에서 끝난다
    (run / "fleet_record.jsonl").write_text("".join(json.dumps(x) + "\n" for x in lines),
                                            encoding="utf-8")
    hole = rows[-1]["t"] - 3.0
    kept = [r for r in rows if not hole < r["t"] < hole + 0.5]
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in kept), encoding="utf-8")
    row = jg.judge_run(run)
    assert row["arrive_t"] is not None and any("truth gap" in w for w in row["invalid"])


def test_too_few_people_wait_samples_make_the_run_invalid(tmp_path):
    run = good_run(tmp_path)
    rows = jg.read_jsonl(run / "people_wait.jsonl")
    thin = rows[::3]  # 5 Hz -> 약 1.7 Hz, 하한 2 Hz 밑
    (run / "people_wait.jsonl").write_text("".join(json.dumps(r) + "\n" for r in thin),
                                           encoding="utf-8")
    row = jg.judge_run(run)
    assert not row["valid"] and any("people_wait" in w for w in row["invalid"])
    (run / "truth.jsonl").unlink()
    assert jg.judge_run(run)["invalid"] == ["no truth.jsonl"]


def test_entry_runs_are_judged_per_run_but_the_verdict_is_reference(tmp_path):
    entry = {**BOX, "mode": "entry", "sim_t_call": 10.9, "sim_t": 11.0}
    rows = [jg.judge_run(good_run(tmp_path, f"run_{k}", box=entry)) for k in (1, 2, 3)]
    assert all(r["valid"] and r["pass"] for r in rows), rows
    assert jg.verdict(rows) == "REFERENCE"


def test_mixing_start_and_entry_runs_is_an_error(tmp_path, capsys):
    entry = {**BOX, "mode": "entry", "sim_t_call": 10.9, "sim_t": 11.0}
    runs = [good_run(tmp_path, "run_1"), good_run(tmp_path, "run_2"),
            good_run(tmp_path, "run_3", box=entry)]
    with pytest.raises(ValueError):
        jg.verdict([jg.judge_run(r) for r in runs])
    assert jg.main([str(r) for r in runs]) == 2
    assert capsys.readouterr().out.startswith("error: start and entry runs are mixed")


def test_the_verdict_needs_three_different_valid_runs_that_all_pass(tmp_path):
    rows = [jg.judge_run(good_run(tmp_path, f"run_{k}")) for k in (1, 2, 3)]
    assert jg.verdict(rows) == "PASS"
    assert jg.verdict(rows[:2]) == "INCOMPLETE"
    assert jg.verdict([rows[0], rows[0], rows[0]]) == "INCOMPLETE"
    assert jg.verdict([*rows[:2], {**rows[2], "pass": False}]) == "FAIL"
    assert jg.verdict([*rows[:2], {**rows[2], "valid": False}]) == "INVALID"
    # 무효가 실패를 가리지 않는다
    assert jg.verdict([rows[0], {**rows[1], "pass": False},
                       {**rows[2], "valid": False, "pass": False}]) == "FAIL"


def test_the_same_folder_given_three_times_is_incomplete(tmp_path):
    run = str(good_run(tmp_path))
    assert jg.main([run, run, str(Path(run) / ".." / "run_1")]) == 1


def test_main_prints_one_line_per_run_and_the_verdict(tmp_path, capsys):
    runs = [str(good_run(tmp_path, f"run_{k}")) for k in (1, 2, 3)]
    out = tmp_path / "g9.json"
    assert jg.main([*runs, "--out", str(out)]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert lines[-1] == "G9 PASS" and "robot_box_after=0.463" in lines[0]
    assert json.loads(out.read_text(encoding="utf-8"))["verdict"] == "PASS"


def test_the_goal_comes_from_the_reroute_text():
    assert jg.goal_of("another way to W") == "W"
    assert jg.goal_of("backs out to O_IN, then another way") == "W"


def test_bag_times_map_to_the_nearest_truth_within_0_2_s_without_extrapolating():
    pairs = [(1_000_000_000, 40.0), (2_000_000_000, 41.0)]
    assert jg.to_sim(1_150_000_000, pairs) == 40.0
    assert jg.to_sim(1_850_000_000, pairs) == 41.0
    assert jg.to_sim(1_500_000_000, pairs) is None  # 가장 가까운 truth가 0.5 s 떨어짐
    assert jg.to_sim(2_300_000_000, pairs) is None
    assert jg.to_sim(5, []) is None


def test_place_box_uses_the_box_of_the_corridor_schedule():
    box, size = pb.box_of()
    assert (box.x, box.y) == pytest.approx((0.952, 0.595), abs=1e-3)
    assert box.yaw == pytest.approx(BOX["yaw"]) and size == (0.08, 0.08, 0.25)


def test_place_box_records_the_distance_before_the_call_and_right_after_the_box_landed():
    box, size = pb.box_of()
    out = pb.record("entry", box, size, 10.9, 11.4, (0.56, 0.61), 1, (0.62, 0.61))
    assert out["sim_t_call"] == 10.9 and out["sim_t"] == 11.4
    assert out["robot_box_m_call"] == pytest.approx(0.392, abs=1e-3)
    assert out["robot_box_m_after"] == pytest.approx(0.332, abs=1e-3)


def test_place_box_entry_waits_for_the_robot_inside_the_corridor_and_clear_of_the_box():
    box, _ = pb.box_of()
    assert not pb.ready("start", *O_IN, box)  # 첫 truth 직후: bag이 받기 시작하기를 기다린다
    assert pb.ready("start", *O_IN, box, 2.0)
    assert not pb.ready("entry", *O_IN, box)  # x 0.49: 아직 통로 밖
    assert pb.ready("entry", 0.56, 0.61, box)  # 상자 중심에서 0.39 m
    assert not pb.ready("entry", 0.62, 0.61, box)  # 0.33 m: 놓기 거리 0.35 안
    assert not pb.ready("entry", 0.56, 0.30, box)  # 남쪽 통로


def test_place_box_records_whether_a_new_truth_came_after_the_box_landed():
    box, size = pb.box_of()
    stale = pb.record("start", box, size, 4.9, 4.9, O_IN, 1, O_IN, fresh=False)
    assert stale["after_truth"] is False and stale["sim_t"] == stale["sim_t_call"]
    assert pb.record("start", box, size, 4.9, 5.0, O_IN, 1, O_IN)["after_truth"] is True
