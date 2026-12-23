"""단계 4 도구 시험(guard.py · arms.py · person.py 길). PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_order.py"""
import json
import math
import os
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[4] / "tools" / "nav_bench")]
import arms  # noqa: E402
import guard as gd  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import person  # noqa: E402


def test_hold_spans_join_stop_dodge_wait_and_break_on_idle_or_silence():
    rows = [(0.0, "idle"), (1.0, "stop"), (1.2, "stop"), (1.4, "dodge"), (1.6, "wait"), (1.8, "idle"),
            (5.0, "stop"), (7.0, "stop")]
    spans = gd.hold_spans(rows)
    assert [(a, round(b, 2)) for a, b, _ in spans] == [(1.0, 1.8), (5.0, 5.5), (7.0, 7.5)]
    assert spans[0][2] == {"stop": 1, "dodge": 1, "wait": 1}
    c = gd.counts(rows)
    assert (c["stop"], c["dodge"]) == (3, 1)  # 5.0 뒤 2 s 끊김이라 7.0은 새 멈춤


def test_misjudged_counts_only_inside_guard_spans_and_splits_after_the_caps():
    guard = [(t / 10, "stop") for t in range(0, 300)]  # 0 ~ 30 s 내내 멈춤
    fsm = [(0.0, "MOVING", "", "g"), (5.0, "RECOVERING", "wait", "g"), (6.0, "MOVING", "", "g"),
           (12.0, "MOVING", "backup", "g"), (40.0, "RECOVERING", "", "g")]
    out = gd.misjudged(guard, fsm, [3.0, 25.0, 30.3, 31.5])
    assert out["fsm"] == [5.0] and out["fsm_after_cap"] == [12.0]  # 40 s는 감싸개 밖
    assert out["progress"] == [3.0] and out["progress_after_cap"] == [25.0, 30.3]
    assert out["progress_within_1s_after"] == []  # 31.5는 끝(30.4) 뒤 1.1 s


def _line(t, robot=1, x=0.0, speed=0.0, yaw=0.0, n=200):
    return [(t + k * 0.1, x + speed * k * 0.1 * math.cos(yaw), 0.5, yaw) for k in range(n)]


def test_two_facing_robots_standing_with_goals_over_15_s_are_a_mutual_block():
    truth = {"pode1": _line(0.0, x=0.5, n=250), "pode2": _line(0.0, x=1.1, yaw=math.pi, n=250)}
    fsm = {"pode1": [(0.0, "MOVING", "", "R-1")], "pode2": [(0.0, "RECOVERING", "wait", "R-2")]}
    block, meet = gd.pairs(truth, fsm)
    assert len(block) == 1 and block[0][0] == "pode1:pode2" and block[0][2] > 15.0
    assert meet == []  # 0.6 m 밖
    fsm["pode2"] = [(0.0, "IDLE", "", "")]  # goal이 없으면 막힘이 아니다
    assert gd.pairs(truth, fsm)[0] == []
    truth["pode2"] = _line(0.0, x=1.1, n=250)  # 같은 쪽을 보면 마주 보지 않는다
    assert gd.pairs(truth, {"pode1": fsm["pode1"], "pode2": [(0.0, "MOVING", "", "x")]})[0] == []


def test_a_face_to_face_meeting_is_inside_0_6_m():
    truth = {"pode1": _line(0.0, x=0.5, speed=0.05, n=100), "pode2": _line(0.0, x=1.3, speed=0.05, yaw=math.pi, n=100)}
    _, meet = gd.pairs(truth, {})
    assert len(meet) == 1


def test_person_hits_use_the_wall_clock_track():
    body = mt.footprint()
    track = [(t / 10, 1.0, 0.55, 0.0) for t in range(50)]
    person_track = [(t / 10, 1.139 - 0.01 * t, 0.55) for t in range(50)]
    hits = gd.person_hits(track, person_track, body, mv.to_world, mv._inside, mv._seg_dist)
    assert len(hits) == 1 and 0.0 < hits[0] < 5.0


def test_log_events_find_progress_failures_and_dodge_kinds():
    text = ("[component_container_isolated-9] [ERROR] [100.25] [pode2.controller_server]: Failed to make progress\n"
            "[x] [INFO] [101.0] [pode1.controller_server]: CLOSING_DODGE kind=back_left m=0.15\n")
    progress, closing = gd.log_events(text)
    assert progress == {"pode2": [100.25]}
    assert closing == {"pode1": {"CLOSING_DODGE": 1, "kind=back_left": 1}}


LIVE_STOP = "\n".join(
    [f"{r} controller_server:FollowPathMPPI_G_settle_A3_e_f_g.plugin String value is: {gd.SHIM}" for r in ("pode1", "pode2", "pode3")]
    + [f"{r} controller_server:FollowPathMPPI_G_settle_A3_e_f_g.closing_guard_mode String value is: stop" for r in ("pode1", "pode2", "pode3")]
    + [f"{r} controller_server:FollowPathMPPI_G_settle_A3_e_f_g.closing_guard_inner_controller String value is: {gd.ROTATION}"
       for r in ("pode1", "pode2", "pode3")]
    + [f"{r} controller_server:progress_checker.plugin String value is: {gd.GUARD_PC}" for r in ("pode1", "pode2", "pode3")]
    + [f"{r} controller_server:progress_checker.closing_guard_inner_progress_checker String value is: "
       f"nav2_controller::{'Pose' if r != 'pode3' else 'Simple'}ProgressChecker" for r in ("pode1", "pode2", "pode3")]
    + [f"{r} controller_server:progress_checker.movement_time_allowance Double value is: 3.0" for r in ("pode1", "pode2")]
    + [f"{r} planner_server:GridBased.plugin String value is: nav2_smac_planner::SmacPlanner2D" for r in ("pode1", "pode2")])


def test_live_params_must_show_the_arm_the_run_asked_for():
    assert gd.live_problems(LIVE_STOP, "stop") == []
    assert any("closing_guard_mode=stop (want dodge)" in p for p in gd.live_problems(LIVE_STOP, "dodge"))
    assert any(".plugin" in p for p in gd.live_problems(LIVE_STOP, "off"))
    assert gd.live_problems("", "off") == ["no live params"]


def _verdict(tmp, name, arm, **kw):
    (tmp / name).mkdir()
    v = {"arm": arm, "valid": True, "contacts": [], "isolated": 0, "violations": [], "all_shipped": True, "order_s": 100.0,
         "mutual_block": [], "face_meets": 1, "stall_misjudged": 0, "stall_after_cap": 0, "person_contacts": {},
         "guard": {}, "fails": [], **kw}
    f = tmp / name / "verdict.json"
    f.write_text(json.dumps(v), encoding="utf-8")
    _verdict.n = getattr(_verdict, "n", 0) + 1  # arms.runs는 verdict.json을 쓴 차례(mtime)로 판을 세운다
    os.utime(f, (1e9 + _verdict.n, 1e9 + _verdict.n))


def test_arms_apply_readme_2_4_and_the_two_run_early_stop(tmp_path):
    for k in range(3):
        _verdict(tmp_path, f"off{k}", "off", contacts=["pode1:pode2"] * (k == 0))
        _verdict(tmp_path, f"stop{k}", "stop", order_s=125.0, stall_misjudged=int(k == 1))
        _verdict(tmp_path, f"dodge{k}", "dodge", contacts=["pode1:walls"] * 2 if k < 2 else [], fails=["접촉"] * (k < 2),
                 face_meets=0)
    s, v, bad = arms.table(arms.runs(tmp_path))
    assert v["stop"] == {"a": True, "b": True, "c": True, "d": False, "e": True, "f": False}
    assert v["dodge"]["a"] is False and v["dodge"]["e"] == "확인 못 함" and v["dodge"]["d"] is True
    assert arms.early(arms.runs(tmp_path), "dodge") == ["접촉 pode1:walls"] and arms.early(arms.runs(tmp_path), "off") == []
    assert bad == []
    other = tmp_path / "other"
    other.mkdir()
    for k in range(2):  # 바탕 판의 기준(모니터 · 청소 바퀴)만 같으면 조기 종료하지 않는다
        _verdict(other, f"off{k}", "off", fails=["모니터", "청소 2바퀴", "격리"])
    assert arms.early(arms.runs(other), "off") == ["격리"]


def test_the_person_path_stays_clear_of_boxes_and_shelves():
    assert person.check() == 0
    assert (person.PERSON.size, person.PERSON.speed, person.PERSON.yield_m, person.PERSON.collide) == (
        (0.04, 0.25), 0.10, 0.0, False)


def test_the_caps_count_from_the_start_of_a_chain_of_guard_spans_less_than_1_s_apart():
    guard = [(t / 10, "stop") for t in range(0, 60)] + [(t / 10, "stop") for t in range(66, 200)]  # 6.0 ~ 6.6 s 끊김
    fsm = [(0.0, "MOVING", "", "g"), (11.0, "RECOVERING", "", "g")]
    out = gd.misjudged(guard, fsm, [])
    assert out["fsm_after_cap"] == [11.0] and out["fsm"] == []  # 6.6 s에서 다시 세지 않는다


def test_sim_clock_maps_the_wall_clock_onto_gazebo_time():
    clock = gd.SimClock([(100.0, 10.0), (102.0, 11.8)])  # 실시간 비 0.9
    assert clock(101.0) == pytest.approx(10.9) and clock(104.0) == pytest.approx(13.8)


def test_person_rows_gazebo_did_not_take_are_left_out(tmp_path):
    f = tmp_path / "person.csv"
    f.write_text("sim_t,wall_t,x,y,ok\n1.0,5.0,1.139,0.6,1\n1.05,5.05,1.139,0.595,0\n", encoding="utf-8")
    assert gd.person_track(f) == ([(1.0, 1.139, 0.6)], 1)
    f.write_text("sim_t,wall_t,x,y\n1.0,5.0,1.139,0.6\n", encoding="utf-8")  # ok 칸 없는 옛 기록은 모두 받음
    assert gd.person_track(f) == ([(1.0, 1.139, 0.6)], 0)


def test_arms_keep_isolation_and_violations_apart_and_a_block_is_never_unconfirmed(tmp_path):
    for k in range(3):
        _verdict(tmp_path, f"off{k}", "off", isolated=int(k == 0))
        _verdict(tmp_path, f"stop{k}", "stop", violations=["v"] * (k == 0), face_meets=0,
                 mutual_block=[["pode1:pode2", 1.0, 16.0]] * (k == 1))
        _verdict(tmp_path, f"dodge{k}", "dodge", contacts=["pode1:walls"], contact_events={"pode1:walls": 2})
    s, v, _ = arms.table(arms.runs(tmp_path))
    assert v["stop"]["b"] is False and v["stop"]["e"] is False
    assert s["dodge"]["contacts"] == 6 and v["dodge"]["a"] is False


def test_early_stop_needs_the_same_contact_pair(tmp_path):
    _verdict(tmp_path, "s1", "stop", contacts=["pode1:walls"], fails=["접촉"])
    _verdict(tmp_path, "s2", "stop", contacts=["pode1:pode2"], fails=["접촉"])
    assert arms.early(arms.runs(tmp_path), "stop") == []
