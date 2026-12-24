"""주문 판 도구 시험(ROS 없이). python -m pytest -q -p no:cacheprovider test_order.py"""
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "pc/fleet_core")]
import judge as jd  # noqa: E402
import layout  # noqa: E402
import person  # noqa: E402
import person_sums as ps  # noqa: E402
import pose_alarms as pa  # noqa: E402


def test_boxes_and_the_person_path_stay_clear():
    assert layout.check() == 0 and person.check() == 0
    assert (person.PERSON.size, person.PERSON.speed, person.PERSON.yield_m) == ((0.04, 0.25), 0.06, 0.0)


def test_the_person_model_is_seen_but_does_not_push():
    text = person.model_sdf()
    assert "<collision" not in text and "<visual" in text and text.endswith("</sdf>")


def test_sim_clock_maps_the_wall_clock_onto_gazebo_time():
    clock = ps.SimClock([(100.0, 10.0), (102.0, 11.8)])  # 실시간 비 0.9
    assert clock(101.0) == pytest.approx(10.9) and clock(104.0) == pytest.approx(13.8)


def test_person_rows_gazebo_did_not_take_are_left_out(tmp_path):
    f = tmp_path / "person.csv"
    f.write_text("sim_t,wall_t,x,y,ok\n1.0,5.0,1.139,0.6,1\n1.05,5.05,1.139,0.595,0\n1.1,5.1", encoding="utf-8")
    assert ps.person_track(f) == ([(1.0, 1.139, 0.6)], 1)


def test_person_near_gives_the_gap_between_body_and_circle_and_counts_touches():
    track = [(t / 10, 1.0, 0.55, 0.0) for t in range(100)]
    # 앞 0.139 m에서 다가와 닿았다가 물러났다가 다시 닿는다
    far = lambda t: 0.139 - 0.03 * min(t, 2.0) if t < 3 else 0.139 if t < 5 else 0.08  # noqa: E731
    got = ps.person_near(track, [(t / 10, 1.0 + far(t / 10), 0.55) for t in range(100)])
    assert got["touches"] == 2 and got["min_at_s"] is not None
    assert got["min_cm"] == pytest.approx(0.0, abs=0.06)
    clear = ps.person_near(track, [(t / 10, 1.139, 0.55) for t in range(100)])
    assert (clear["min_cm"], clear["touches"]) == (pytest.approx(5.9, abs=0.05), 0)
    side = ps.person_near([(0.0, 1.0, 0.55, math.pi / 2)], [(0.0, 1.139, 0.55)])  # 옆으로 서면 바퀴까지 반폭 5.6 cm
    assert side["min_cm"] == pytest.approx(4.3)
    assert ps.person_near(track, []) == {"min_cm": None, "min_at_s": None, "touches": 0, "touch_s": []}


FSM = [(0.0, "MOVING", "", ""), (1.0, "RECOVERING", "wait", ""), (2.0, "RECOVERING", "backup", ""), (3.0, "MOVING", "", ""),
       (4.0, "RECOVERING", "", ""),  # 자가 복구: 양보가 아니다
       (5.0, "RECOVERING", "wait", ""), (6.5, "BLOCKED", "handover", "person"), (6.7, "BLOCKED", "handover", "person"),
       (7.0, "MOVING", "", ""), (9.0, "BLOCKED", "", "person"), (9.5, "BLOCKED", "handover", "object"),
       (10.0, "BLOCKED", "handover", "person")]


def test_yield_spans_need_recovering_and_a_step():
    got = ps.yield_spans(FSM)
    assert got == {"n": 2, "total_s": 3.5, "spans": [(1.0, 2.0, ["wait", "backup"]), (5.0, 1.5, ["wait"])]}
    assert ps.yield_spans([]) == {"n": 0, "total_s": 0, "spans": []}


def test_handovers_count_reports_and_time_the_first_fleet_answer():
    events = [(5.0, "pode1", "REROUTE", "before"), (6.9, "pode1", "LOCAL_YIELD", "ends"), (8.5, "pode1", "ZONE_MARKED_BLOCKED", ""),
              (8.5, "pode1", "REROUTE", "")]
    got = ps.handovers(FSM, events)
    assert (got["reports"], got["first_s"]) == (3, 6.5)
    assert got["each"] == [{"t": 6.5, "reports": 2, "answer": "ZONE_MARKED_BLOCKED", "answer_after_s": 2.0},
                           {"t": 10.0, "reports": 1, "answer": None, "answer_after_s": None}]
    # 다음 넘김 뒤의 답을 앞 넘김의 답으로 세지 않는다
    late = ps.handovers(FSM, [(10.4, "pode1", "CLEAN_LINE_DEFERRED", "")])["each"]
    assert late[0]["answer"] is None and late[1]["answer_after_s"] == 0.4
    assert ps.handovers([], []) == {"reports": 0, "first_s": None, "each": []}


def test_node_holds_tell_taken_nodes_from_only_told_ones():
    events = [(1.0, "pode1", "LOCAL_YIELD", "wait"), (2.0, "pode1", "LOCAL_YIELD", "holds E-3 where it stands"),
              (3.0, "pode1", "LOCAL_YIELD", "stands on Q2, which pode2 holds"), (4.0, "pode1", "ROBOT_ISOLATED", "x; holds E-1")]
    got = ps.node_holds(events)
    assert (got["held"], got["only_told"], len(got["each"])) == (1, 1, 2)


def test_dodges_count_only_the_lines_of_the_rule():
    log = "\n".join(f"[pode_fsm_node-7] [INFO] [{t}.5] [{who}.pode_fsm]: {text}" for t, who, text in (
        (1, "pode1", "PERSON_DODGE on mode=stop person=(1.14,0.60)"), (2, "pode1", "PERSON_DODGE mode=back person=unseen"),
        (3, "pode2", "PERSON_DODGE on mode=go person=(1.14,0.60)"), (4, "pode1", "PERSON_DODGE handover mode=help person=unseen"),
        (5, "pode1", "LOCAL_YIELD wait"), (6, "pode1", "PERSON_DODGE off why=clear after=5.0s")))
    assert ps.dodges(log, "pode1") == {"n": 1, "modes": {"stop": 1, "back": 1}, "handed": 1, "drove_s": 5.0, "ended": {"clear": 1}}
    assert ps.dodges(log, "pode2")["n"] == 1 and ps.dodges("", "pode1")["n"] == 0


def test_what_the_lidar_took_for_a_person_is_told_apart_by_the_true_positions():
    log = "\n".join(f"[pode_fsm_node-7] [INFO] [{t}.5] [{who}.pode_fsm]: {text}" for t, who, text in (
        (1, "pode3", "PERSON_MOVER at=(1.14,0.50)"), (2, "pode3", "PERSON_DODGE on mode=back person=(1.14,0.52) by=lidar"),
        (3, "pode3", "PERSON_MOVER at=(0.60,0.50)"), (4, "pode3", "PERSON_MOVER at=(1.60,0.90)"),
        (5, "pode3", "PERSON_DODGE on mode=stop person=(1.60,0.90)"), (6, "pode3", "PERSON_DODGE on mode=stop person=unseen"),
        (7, "pode2", "PERSON_MOVER at=(1.14,0.50)"), (8, "pode3", "PERSON_DODGE mode=back person=(1.60,0.90) by=lidar")))
    got = ps.movers(log, "pode3", lambda t: (1.139, 0.45), lambda t: {"pode1": (0.55, 0.58), "pode3": (1.60, 0.90)}, lambda t: t + 100)
    assert got["found"] == {"person": 1, "robot": 1, "still": 1, "unknown": 0}
    assert got["drove"] == {"person": 1, "robot": 0, "still": 0, "unknown": 0}
    assert got["each"][0] == (101.5, "found", 1.14, 0.5, "person") and got["each"][2][-1] == "pode1"
    assert ps.movers(log, "pode1", lambda t: None, lambda t: {}, float)["each"] == []
    assert ps.what_is_at((1.0, 0.5), None, {}) == "still"
    gone = ps.movers(log, "pode3", lambda t: None, lambda t: {"pode1": (0.55, 0.58), "pode2": None}, float)  # 참 자리 기록이 빈 때
    assert gone["found"] == {"person": 0, "robot": 1, "still": 0, "unknown": 2}


def test_covers_needs_the_record_to_start_before_the_robots_move():
    times = [10.0 + k for k in range(11)]
    assert ps.covers(times, 20.0) and ps.covers(times, 20.0, start=10.5) and not ps.covers(times, 20.0, start=9.0)


def test_covers_finds_a_late_end_and_a_hole():
    assert ps.covers([0, 1, 2, 3], 4) and not ps.covers([0, 1], 10) and not ps.covers([0, 9], 10) and not ps.covers([], 1)


def live(dodge="True", movers="True"):
    rows = [f"{r} pode_fsm:{k} Boolean value is: {v}" for r in jd.ROBOTS
            for k, v in (("vision_link", "True"), ("person_dodge", dodge), ("person_dodge_movers", movers))]
    for r in jd.CARRIERS:
        rows += [f"{r} controller_server:progress_checker.plugin String value is: nav2_controller::PoseProgressChecker",
                 f"{r} controller_server:progress_checker.movement_time_allowance Double value is: 3.0",
                 f"{r} planner_server:GridBased.plugin String value is: nav2_smac_planner::SmacPlanner2D"]
    return "\n".join(rows)


def test_live_params_must_show_what_the_run_asked_for():
    assert ps.live_problems(live(), True) == [] and ps.live_problems(live("False"), False) == []
    assert len(ps.live_problems(live("False"), True)) == 3
    assert ps.live_problems("", True) == ["no live params"]
    assert ps.live_problems(live(), True, True) == [] and len(ps.live_problems(live(movers="False"), True, True)) == 3


def test_the_new_switches_are_checked_only_when_the_run_wrote_them():
    new = "\n".join(f"{r} pode_fsm:loc_watch Boolean value is: True\n{r} peer_obstacles:pass_margin_m Double value is: "
                    f"{0.04 if r == 'pode3' else 0.0}" for r in jd.ROBOTS)
    assert ps.live_problems(live(), True, True) == []  # 스위치가 생기기 전의 판
    assert ps.live_problems(f"{live()}\n{new}", True, True, loc_watch="1", margin="0.04") == []
    assert len(ps.live_problems(f"{live()}\n{new}", True, True, loc_watch="0", margin="0")) == 4
    assert len(ps.live_problems(live(), True, True, loc_watch="1", margin="0.04")) == 6


def folder_of(tmp_path, last_person):
    (tmp_path / "meta.txt").write_text("a layout 1 person_dodge 1 gui false built x\n", encoding="utf-8")
    (tmp_path / "live_params.txt").write_text(live(), encoding="utf-8")
    (tmp_path / "launch.log").write_text("".join(f"[pode_fsm_node-7] [INFO] [{1000 + t}.5] [{r}.pode_fsm]: PERSON_MOVER at=({x},{y})\n" for t, r, x, y in (
        (3, "pode1", 1.14, 0.55), (4, "pode1", 0.8, 0.2), (30, "pode2", 1.14, 0.55))), encoding="utf-8")
    (tmp_path / "monitor.log").write_text("[INFO] [1020.0] [scenario_monitor]: scenario PASS\n", encoding="utf-8")
    (tmp_path / "person.csv").write_text("sim_t,wall_t,x,y,ok\n" + "".join(
        f"{t},{1000 + t},1.139,0.55,1\n" for t in range(last_person + 1)), encoding="utf-8")
    (tmp_path / "fleet_record.jsonl").write_text("\n".join(json.dumps(r) for r in (
        {"t": 7.5, "in": "tick"}, {"t": 8.5, "out": "EventOut", "robot": "pode1", "code": "REROUTE", "detail": "d", "level": "INFO"},
        {"t": 9.0, "out": "EventOut", "robot": "pode2", "code": "LOCAL_YIELD", "detail": "holds Q2 where it stands", "level": "INFO"},
    )) + '\n{"t": 9', encoding="utf-8")
    jd.read_bag.extra = ({r: [1000.0 + t for t in range(23)] for r in jd.ROBOTS},
                         {r: [(1000.0 + t, *rest) for t, *rest in (FSM if r == "pode1" else [])] for r in jd.ROBOTS},
                         [(1000.0, 0.0), (1022.0, 22.0)])
    return {r: [(1000.0 + t, 0.5 + 0.3 * k, 0.2, 0.0) for t in range(23)] for k, r in enumerate(jd.ROBOTS)}


def test_person_part_reads_a_run_folder_in_sim_time(tmp_path):
    got = jd.person_part(tmp_path, folder_of(tmp_path, 20))
    assert got["problems"] == [] and got["person_dodge"] is True
    assert got["yields"]["pode1"]["n"] == 2 and got["handovers"]["pode1"]["each"][0]["answer_after_s"] == 2.0
    assert got["node_holds"]["pode2"]["held"] == 1 and got["person_near"]["pode3"]["touches"] == 0
    assert [e[0::4] for e in got["movers"]["pode1"]["each"]] == [(3.5, "person"), (4.5, "pode2")]
    assert got["movers"]["pode2"]["found"] == {"person": 0, "robot": 0, "still": 0, "unknown": 1}  # 사람 기록이 끊긴 때
    json.dumps(got)


def test_a_run_whose_person_or_detections_stop_early_is_flagged(tmp_path):
    truth = folder_of(tmp_path, 10)
    jd.read_bag.extra[0]["pode2"] = []
    assert jd.person_part(tmp_path, truth)["problems"] == ["person track missing or stops", "vision/detections of pode2 missing or stops"]


def test_a_run_without_a_monitor_verdict_is_judged_up_to_its_end_line(tmp_path):
    """상한에 걸려 끝난 판: run.sh의 end 줄까지 기록이 이어졌는지 본다."""
    from datetime import datetime, timezone
    truth = folder_of(tmp_path, 10)
    assert jd.ended(tmp_path) == 1020.0
    (tmp_path / "monitor.log").write_text("", encoding="utf-8")
    assert jd.ended(tmp_path) is None
    stop = datetime.fromtimestamp(1019, timezone.utc).isoformat()
    with open(tmp_path / "meta.txt", "a", encoding="utf-8") as f:
        f.write(f"end: MEMSTOP 1790 MB {stop}\n")
    assert jd.ended(tmp_path) == 1019.0
    assert jd.person_part(tmp_path, truth)["problems"] == ["person track missing or stops"]


def test_shipped_orders_are_read_from_the_fleet_record(tmp_path):
    f = tmp_path / "fleet_record.jsonl"
    f.write_text("\n".join(json.dumps(r) for r in (
        {"t": 70.0, "out": "ReportOrderCmd", "order_id": "R-001", "status": "BOUND"},
        {"t": 76.7, "out": "ReportOrderCmd", "order_id": "R-001", "status": "SHIPPED"},
        {"t": 80.0, "out": "ReportOrderCmd", "order_id": "R-001", "status": "SHIPPED"})) + '\n{"t": 9', encoding="utf-8")
    assert ps.shipped(f) == {"R-001": 76.7} and ps.shipped(tmp_path / "none.jsonl") == {}


def test_a_person_record_that_starts_after_the_robots_move_is_flagged(tmp_path):
    truth = folder_of(tmp_path, 20)
    truth["pode1"] = [(t, x + (0.5 if t >= 1002.0 else 0.0), y, yaw) for t, x, y, yaw in truth["pode1"]]
    assert jd.person_part(tmp_path, truth)["problems"] == []
    # 제자리에서 돌거나 1 cm만 움직인 것도 움직인 것이다
    track = truth["pode1"]
    for moved in ([(t, x, y, yaw + 0.2 * (t >= 1002.0)) for t, x, y, yaw in folder_of(tmp_path, 20)["pode1"]],
                  [(t, x + 0.01 * (t >= 1002.0), y, yaw) for t, x, y, yaw in folder_of(tmp_path, 20)["pode1"]]):
        assert jd.first_move({**truth, "pode1": moved}) == 1002.0
    truth["pode1"] = track
    lines = (tmp_path / "person.csv").read_text(encoding="utf-8").splitlines()
    (tmp_path / "person.csv").write_text("\n".join([lines[0], *lines[10:]]) + "\n", encoding="utf-8")
    assert jd.person_part(tmp_path, truth)["problems"] == ["person track missing or stops"]


def verdict(**change):
    base = {"valid": True, "why": [], "ended_by": "finished", "contacts": [], "isolated": 0, "shipped_s": {f"R-00{k}": 90.0 * k for k in range(1, 7)},
            "person_near": {r: {"touches": 0} for r in jd.ROBOTS}}
    return base | change


def test_the_rerun_is_judged_by_its_three_rows_only():
    """README의 dock_1 표: 주문 6개, 사람과 닿음 0, 물건 · 로봇끼리 닿음 0. 격리는 기록만 한다."""
    assert jd.rerun(verdict()) == {"judged": True, "passed": True, "broke": []}
    assert jd.rerun(verdict(isolated=1))["passed"]
    assert jd.rerun(verdict(shipped_s={"R-001": 76.7}))["broke"] == ["주문"]
    touched = {r: {"touches": int(r == "pode3")} for r in jd.ROBOTS}
    assert jd.rerun(verdict(person_near=touched, contacts=["pode1:walls"]))["broke"] == ["사람과 닿음", "물건 · 로봇끼리 닿음"]


def test_a_run_stopped_by_a_limit_counts_only_after_every_order_shipped():
    stopped = {"valid": False, "why": ["no summary"], "ended_by": "MEMSTOP 1790 MB"}
    assert jd.rerun(verdict(**stopped | {"ended_by": "2400 s limit"}))["passed"]
    for other in ("finished", "launch died", ""):  # 모니터나 launch가 죽어 끝난 판은 판정하지 않는다
        assert not jd.rerun(verdict(**stopped | {"ended_by": other}))["judged"]
    assert jd.rerun(verdict(**stopped))["passed"]
    assert jd.rerun(verdict(**stopped, shipped_s={"R-001": 76.7})) == {"judged": False, "passed": False, "broke": ["주문"]}
    assert not jd.rerun(verdict(**stopped | {"why": ["no summary", "person track missing or stops"]}))["judged"]


def test_a_pose_alarm_is_false_only_when_the_pose_was_right_just_before_it():
    """pose_alarms.py: 울리기 전 4초 안에 5 cm나 10도를 넘은 적이 없으면 헛경보."""
    fine = [(float(t), 0.03, 4.0) for t in range(100)]
    turned = [e if e[0] < 40 else (e[0], 0.03, 67.0) for e in fine]
    assert pa.sort_alarms([50.0], fine) == [(50.0, 3.0, 4.0, "헛경보")]
    assert pa.sort_alarms([43.0], turned) == [(43.0, 3.0, 67.0, "맞음")]
    assert pa.sort_alarms([500.0], fine)[0][-1] == "모름"


def test_a_lost_robot_that_never_rings_is_counted_as_missed():
    lost = [(float(t), 0.5 if 40 <= t <= 70 else 0.02, 3.0) for t in range(100)]
    assert pa.missed(lost, []) == [(40.0, 30.0)] and pa.missed(lost, [43.0]) == []
    assert pa.missed(lost, [90.0]) == [(40.0, 30.0)]  # 한참 뒤에 울린 것은 놓친 것이다
    assert pa.missed([e for e in lost if e[0] < 48], []) == []  # 10초가 안 된다
