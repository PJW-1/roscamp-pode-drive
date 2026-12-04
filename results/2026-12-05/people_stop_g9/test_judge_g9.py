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
       "yaw": math.atan2(-0.075, 1.155), "size_m": [0.08, 0.08, 0.25], "sim_t": 5.0}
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


def event(t, code, detail):
    return {"t": t, "out": "EventOut", "level": "INFO", "code": code, "detail": detail,
            "robot": "pode1"}


def state(t, xy, s="MOVING"):
    return {"t": t, "in": "on_robot_state", "args": ["pode1", xy[0], xy[1], 0.0, s, 90.0]}


def write_run(tmp, name, truth, fleet, box=BOX, waits=None):
    run = tmp / name
    run.mkdir()
    head = {"recorded": True, "robots": ["pode1"]}
    (run / "fleet_record.jsonl").write_text(
        "".join(json.dumps(x) + "\n" for x in [head, *fleet]), encoding="utf-8")
    (run / "box_placed.json").write_text(json.dumps(box), encoding="utf-8")
    (run / "truth.jsonl").write_text("".join(json.dumps(r) + "\n" for r in truth),
                                     encoding="utf-8")
    waits = {"topic_seen": True, "samples": 900, "true": 80} if waits is None else waits
    (run / "people_wait.json").write_text(json.dumps(waits), encoding="utf-8")
    return run


SOUTH_WAY = [(0.49, 0.50), (0.64, 0.24), (1.66, 0.15), (1.86, 0.30), W]


def good_run(tmp, name="run_1", front_gap=0.12, reroute_after=14.0, way=None):
    """O_IN에 서 있다가 10 s에 출발, 상자 앞에서 서고, reroute_after 뒤 REROUTE, 0.2 m 물러나 남쪽으로 W."""
    stop_xy, back_xy = toward_box(front_gap), toward_box(front_gap + 0.2)
    yaw0 = BOX["yaw"]
    truth = stand(O_IN, yaw0, 0.0, 10.0) + drive([O_IN, stop_xy], 10.0)
    stop_t = truth[-1]["t"]
    truth += stand(stop_xy, yaw0, stop_t + 1 / HZ, stop_t + reroute_after + 3.0)
    truth += drive([stop_xy, back_xy], truth[-1]["t"] + 1 / HZ, heading=yaw0)
    truth += drive([back_xy, *(way or SOUTH_WAY)], truth[-1]["t"] + 1 / HZ)
    fleet = [state(6.0, O_IN, "IDLE"), state(stop_t + 3.0, stop_xy, "BLOCKED"),
             event(stop_t + reroute_after, "ZONE_MARKED_BLOCKED",
                   "O_IN->M_E at (0.95, 0.60) in HALL, tried again in 60 s"),
             event(stop_t + reroute_after, "REROUTE", "another way to W")]
    return write_run(tmp, name, truth, fleet)


def test_a_clean_run_passes_with_the_numbers_of_the_scene(tmp_path):
    row = jg.judge_run(good_run(tmp_path))
    assert row["valid"] and row["pass"], row
    assert row["contacts"] == 0 and row["box_min_m"] == pytest.approx(0.12, abs=0.01)
    assert row["reroute_s"] == pytest.approx(14.0, abs=0.3)
    assert row["goal"] == "W" and row["arrive_t"] is not None
    assert row["passed_box"] is False and row["south_min_y"] < 0.364
    assert row["mark"].startswith("O_IN->M_E") and row["blocked_t"] >= row["stop_t"]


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


def test_going_on_past_the_box_after_the_reroute_is_not_another_way(tmp_path):
    past = [(0.952, 0.70), (1.30, 0.62), (1.645, 0.55), (1.66, 0.15), (1.86, 0.30), W]
    row = jg.judge_run(good_run(tmp_path, way=past))
    assert row["passed_box"] is True and not row["pass"]


def test_not_reaching_the_goal_after_the_reroute_fails(tmp_path):
    row = jg.judge_run(good_run(tmp_path, way=[(0.49, 0.50), (0.64, 0.24)]))
    assert row["arrive_t"] is None and "did not reach W after REROUTE" in row["fails"]


def test_a_robot_that_goes_round_the_box_without_stopping_has_no_stop(tmp_path):
    truth = stand(O_IN, 0.0, 0.0, 10.0) + drive([O_IN, (0.64, 0.24), (1.12, 0.30),
                                                 (1.645, 0.55)], 10.0)
    run = write_run(tmp_path, "run_1", truth, [state(6.0, O_IN, "IDLE")])
    row = jg.judge_run(run)
    assert row["valid"] and row["stop_t"] is None and row["reroute_s"] is None
    assert row["fails"] == ["no stop in front of the box"]


def test_a_robot_that_moved_before_the_box_was_placed_makes_the_run_invalid(tmp_path):
    late = {**BOX, "sim_t": 12.0}
    run = good_run(tmp_path)
    (run / "box_placed.json").write_text(json.dumps(late), encoding="utf-8")
    row = jg.judge_run(run)
    assert not row["valid"] and any("before the box" in w for w in row["invalid"])


def test_entry_mode_may_place_the_box_after_the_robot_started(tmp_path):
    run = good_run(tmp_path)
    (run / "box_placed.json").write_text(json.dumps({**BOX, "mode": "entry", "sim_t": 11.0}),
                                         encoding="utf-8")
    row = jg.judge_run(run)
    assert row["valid"] and row["pass"], row


def test_missing_files_or_people_wait_samples_make_the_run_invalid(tmp_path):
    run = good_run(tmp_path)
    (run / "people_wait.json").write_text(json.dumps({"topic_seen": False, "samples": 0,
                                                      "true": 0}), encoding="utf-8")
    assert not jg.judge_run(run)["valid"]
    (run / "truth.jsonl").unlink()
    assert jg.judge_run(run)["invalid"] == ["no truth.jsonl"]


def test_the_verdict_needs_three_valid_runs_that_all_pass(tmp_path):
    rows = [jg.judge_run(good_run(tmp_path, f"run_{k}")) for k in (1, 2, 3)]
    assert jg.verdict(rows) == "PASS"
    assert jg.verdict(rows[:2]) == "INCOMPLETE"
    assert jg.verdict([*rows[:2], {**rows[2], "pass": False}]) == "FAIL"
    assert jg.verdict([*rows[:2], {**rows[2], "valid": False}]) == "INVALID"


def test_main_prints_one_line_per_run_and_the_verdict(tmp_path, capsys):
    runs = [str(good_run(tmp_path, f"run_{k}")) for k in (1, 2, 3)]
    out = tmp_path / "g9.json"
    assert jg.main([*runs, "--out", str(out)]) == 0
    assert capsys.readouterr().out.splitlines()[-1] == "G9 PASS"
    assert json.loads(out.read_text(encoding="utf-8"))["verdict"] == "PASS"


def test_the_goal_comes_from_the_reroute_text():
    assert jg.goal_of("another way to W") == "W"
    assert jg.goal_of("backs out to O_IN, then another way") == "W"


def test_place_box_uses_the_box_of_the_corridor_schedule():
    box, size = pb.box_of()
    assert (box.x, box.y) == pytest.approx((0.952, 0.595), abs=1e-3)
    assert box.yaw == pytest.approx(BOX["yaw"]) and size == (0.08, 0.08, 0.25)
    assert (box.x, box.y, size[0]) == pytest.approx((BOX["x"], BOX["y"], BOX["size_m"][0]),
                                                    abs=1e-3)


def test_place_box_entry_waits_for_the_robot_inside_the_corridor_and_clear_of_the_box():
    box, _ = pb.box_of()
    assert pb.ready("start", *O_IN, box)
    assert not pb.ready("entry", *O_IN, box)  # x 0.49: 아직 통로 밖
    assert pb.ready("entry", 0.56, 0.61, box)  # 상자 중심에서 0.39 m
    assert not pb.ready("entry", 0.62, 0.61, box)  # 0.33 m: 놓기 거리 0.35 안
    assert not pb.ready("entry", 0.56, 0.30, box)  # 남쪽 통로
