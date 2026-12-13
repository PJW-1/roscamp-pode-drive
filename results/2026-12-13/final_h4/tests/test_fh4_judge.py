"""fh4_judge.py의 순수 함수(끝 상태, DOCK_FRONT, CLEAN_STUCK 기록, 파라미터 대조, 종합, 장면 판정)와 ctl_probe.py 판정."""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import ctl_probe as cp  # noqa: E402
import fh4_judge as fj  # noqa: E402

A3G = "FollowPathMPPI_G_settle_A3_e_f_g"


def _r(t, robot, state, x=0.0, y=0.0):
    return {"time_s": str(t), "robot": robot, "x": str(x), "y": str(y), "state": state}


def _f(t, robot, fsm, fault="NONE"):
    return {"time_s": str(t), "robot": robot, "fsm_state": fsm, "fault": fault}


def _end_rows(t=100.0, states=("IDLE", "IDLE", "IDLE")):
    return [_r(t - 0.5, r, s) for r, s in zip(fj.ROBOTS, states)]


def test_all_idle_at_the_end_passes_even_if_the_fleet_log_missed_the_last_change():
    # 12-12 r6pk0 판 1: 판이 pode3 IDLE 순간 끝나 fleet_robots.csv 마지막 줄은 MOVING이었다
    ok, why, rec = fj.end_state(_end_rows(), [_f(90, "pode3", "MOVING")])
    assert ok is True and why == []
    assert rec["pode3"]["fleet_fsm_state"] == "MOVING"


def test_a_robot_not_idle_or_silent_at_the_end_fails():
    ok, why, _ = fj.end_state(_end_rows(states=("IDLE", "MOVING", "IDLE")), [])
    assert ok is False and "pode2: ends MOVING" in why
    rows = _end_rows()[:2] + [_r(80.0, "pode3", "IDLE")]   # pode3 기록이 판 끝보다 19.5 s 이르다
    ok, why, _ = fj.end_state(rows, [])
    assert ok is False and any(w.startswith("pode3: last row") for w in why)
    ok, why, _ = fj.end_state(_end_rows()[:2], [])
    assert ok is False and "pode3: no robots.csv row" in why


def test_a_fleet_fault_at_the_end_fails():
    ok, why, _ = fj.end_state(_end_rows(), [_f(99, "pode1", "IDLE", "ISOLATED")])
    assert ok is False and "pode1: fleet fault ISOLATED" in why


def test_no_robot_rows_cannot_be_judged():
    assert fj.end_state([], [])[0] is None


def test_dock_front_rows_are_counted_by_code():
    ev = [{"code": "DOCK_FRONT"}, {"code": "DOCKED"}, {"code": "DOCK_FRONT"}]
    assert fj.dock_front_count(ev) == 2 and fj.dock_front_count([]) == 0


def test_clean_stuck_record_stand_time_and_self_resolution():
    track = [_r(t, "pode3", "MOVING", x=1.0 + (0.1 if t >= 70 else 0.0)) for t in range(50, 90, 2)]
    ev = [{"time_s": "55", "source": "pode3", "code": "CLEAN_STUCK"},
          {"time_s": "75", "source": "pode3", "code": "CLEAN_SENT"},
          {"time_s": "60", "source": "pode1", "code": "CLEAN_SENT"}]
    rec = fj.clean_stuck_record(ev, track)
    assert rec == [{"t": 55.0, "stand_s": 15.0, "moved_t": 70.0, "self_resolved": True,
                    "next_clean_event": "CLEAN_SENT", "next_clean_event_t": 75.0}]


def test_clean_stuck_that_never_moves_is_not_resolved():
    track = [_r(t, "pode3", "IDLE", x=1.0) for t in range(50, 90, 2)]
    ev = [{"time_s": "55", "source": "pode3", "code": "CLEAN_STUCK"},
          {"time_s": "75", "source": "pode3", "code": "CLEAN_AT_HOME"}]
    (rec,) = fj.clean_stuck_record(ev, track)
    assert rec["stand_s"] is None and rec["self_resolved"] is False


def test_params_must_change_the_same_keys_to_the_same_values_as_r0():
    want = {"diff": {"dock_front": [True, False], "clean_max_laps": [0, 1]}}
    good = 'params src x\nparams diff {"clean_max_laps": [0, 1], "dock_front": [true, false]}\n'
    assert fj.params_match(good, want)[0] is True
    more = 'params diff {"clean_max_laps": [0, 1], "dock_front": [true, false], "clean_avoid": [false, true]}\n'
    assert fj.params_match(more, want)[0] is False
    other = 'params diff {"clean_max_laps": [0, 2], "dock_front": [true, false]}\n'
    assert fj.params_match(other, want)[0] is False
    assert fj.params_match("nothing\n", want)[0] is False


def test_combine_orders_invalid_fail_undetermined_pass():
    ok = {k: True for k in fj.ITEMS}
    assert fj.combine(ok, [], []) == "PASS"
    assert fj.combine({**ok, "dock_D2": None}, [], []) == "UNDETERMINED"
    assert fj.combine(ok, ["ctl probe unread"], []) == "UNDETERMINED"
    assert fj.combine({**ok, "dock_D2": False}, ["ctl probe unread"], []) == "FAIL"
    assert fj.combine({**ok, "dock_D2": False}, [], ["MEMSTOP"]) == "INVALID"


def test_scene_verdict_needs_every_run_pass():
    runs = {1: {"verdict": "PASS"}, 2: {"verdict": "PASS"}, 3: {"verdict": "PASS"}, 4: {"verdict": "FAIL"}}
    assert fj.scene_verdict(runs, fj.PLAIN)["decision"] == "PASS"
    assert fj.scene_verdict(runs, fj.CART)["decision"] == "FAIL"
    assert fj.scene_verdict({1: {"verdict": "PASS"}}, fj.PLAIN)["decision"] == "UNDETERMINED"
    assert fj.scene_verdict({1: {"verdict": "UNDETERMINED"}, 2: {"verdict": "PASS"}, 3: {"verdict": "PASS"}},
                            fj.PLAIN)["decision"] == "UNDETERMINED"


def test_final_reads_each_run_folder(tmp_path):
    for n, v in ((1, "PASS"), (2, "PASS"), (3, "PASS"), (4, "PASS"), (5, "FAIL")):
        d = tmp_path / f"{n}_on"
        d.mkdir()
        (d / "fh4.json").write_text(json.dumps({"verdict": v, "items": {"laps_end": v == "PASS"}}), encoding="utf-8")
    out = fj.final(tmp_path)
    assert out["plain"]["decision"] == "PASS" and out["cart"]["decision"] == "FAIL"
    assert out["reasons"][5] == ["laps_end"]


def _robot(plugins, defaults, plugin="pode_timing_shim::TimingShim",
           tree="/tmp/nav2_tree_goal_x.xml"):
    return {"controller_plugins": plugins, "goal_plugin": plugin, "tree_defaults": defaults, "tree": tree}


PLAIN = "/s/pode_nav_config/bt/" + cp.PLAIN_TREE
KEEP = "/s/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml"


BASE = ["FollowPath", "FollowPathThrough", "FollowPathReverse", "FollowPathGoal", "FollowPathMPPI"]


def test_ctl_probe_carriers_must_drive_goals_with_the_block_and_the_cleaner_must_not():
    good = {"pode1": _robot(BASE + [A3G], ["FollowPath", A3G]),
            "pode2": _robot(BASE + [A3G], ["FollowPath", A3G]),
            "pode3": _robot(BASE, ["FollowPath", "FollowPathGoal"], plugin=None, tree=PLAIN)}
    assert cp.verdict(good, A3G, ["pode1", "pode2"], ["pode3"])["status"] == "ok"
    # 청소 로봇이 길 유지 트리(cleaner_plan_keep가 안 걸림)
    kept = {**good, "pode3": _robot(BASE, ["FollowPath", "FollowPathGoal"], plugin=None, tree=KEEP)}
    assert cp.verdict(kept, A3G, ["pode1", "pode2"], ["pode3"])["status"] == "bad"
    # 트리가 바뀌지 않음(FollowPathGoal 그대로)
    bad = {**good, "pode2": _robot(BASE + [A3G], ["FollowPath", "FollowPathGoal"])}
    assert cp.verdict(bad, A3G, ["pode1", "pode2"], ["pode3"])["status"] == "bad"
    # 청소 로봇이 블록을 받음
    bad = {**good, "pode3": _robot(BASE + [A3G], ["FollowPath", "FollowPathGoal"], tree=PLAIN)}
    assert cp.verdict(bad, A3G, ["pode1", "pode2"], ["pode3"])["status"] == "bad"
    # 못 읽음
    unread = {**good, "pode1": {"why": "not up"}}
    assert cp.verdict(unread, A3G, ["pode1", "pode2"], ["pode3"])["status"] == "unread"


def test_ctl_probe_reads_every_default_controller_in_a_tree():
    xml = ('<ControllerSelector selected_controller="{c}" default_controller="FollowPath" topic_name="a"/>'
           f'<ControllerSelector selected_controller="{{g}}" default_controller="{A3G}" topic_name="b"/>')
    assert cp.tree_defaults(xml) == ["FollowPath", A3G]


def test_clean_avoid_must_match_the_value_the_run_loads():
    pc = "params diff {{}}\nparams clean_avoid {}\n"
    assert fj.clean_avoid_ok(pc.format("True"), "on")[0] is True
    assert fj.clean_avoid_ok(pc.format("False"), "off")[0] is True
    assert fj.clean_avoid_ok(pc.format("MISSING"), "off")[0] is True    # 키가 없는 빌드는 꺼짐
    assert fj.clean_avoid_ok(pc.format("False"), "on")[0] is False      # A3 합격인데 프로필이 켜지 않음
    assert fj.clean_avoid_ok(pc.format("MISSING"), "on")[0] is False    # 켜야 하는데 빌드에 키가 없음
    # 설치본 기본이 이미 true면 사본 diff에 키가 없어도 실제 값은 True: off 기대와 다르다
    assert fj.clean_avoid_ok(pc.format("True"), "off")[0] is False
    assert fj.clean_avoid_ok("params diff {}\n", "off")[0] is False   # 값 줄이 없으면 보이지 못함


def _mover(end=None, remove=None, last_model=340.0, place=True):
    rows = [{"t": 0.0, "ev": "start"}]
    if place:
        rows.append({"t": 9.8, "ev": "place", "name": "ca_cart", "ok": True})
    rows += [{"t": float(t), "ev": "model", "name": "ca_cart"} for t in range(10, int(last_model) + 1, 10)]
    if end is not None:
        rows.append({"t": end, "ev": "end", "why": "laps_end"})
    if remove is not None:
        rows.append({"t": remove, "ev": "remove", "name": "ca_cart", "ok": True})
    return rows


def test_the_cart_must_stay_until_the_run_end():
    assert fj.cart_held(_mover(), 341.3)[0] is True
    # 판 끝에 mover를 끈 기록(end · remove)은 괜찮다
    assert fj.cart_held(_mover(end=341.0, remove=341.0), 341.3)[0] is True
    # 판 중간에 끝나 카트를 치움(--hold가 안 걸림 등)
    ok, why, _ = fj.cart_held(_mover(end=213.4, remove=213.4, last_model=210), 341.3)
    assert ok is False and "before the run end" in why
    # 카트 자세 기록이 판 끝보다 한참 앞에서 끊김(mover가 죽음)
    ok, why, _ = fj.cart_held(_mover(last_model=200), 341.3)
    assert ok is False and "last cart pose record" in why
    assert fj.cart_held(_mover(place=False), 341.3)[0] is False
    # create 답이 늦어 ok false로 적혀도 그 뒤 모델 기록이 있으면 놓인 것(ca_judge.object_state와 같다)
    late = [r if r.get("ev") != "place" else {**r, "ok": False} for r in _mover()]
    assert fj.cart_held(late, 341.3)[0] is True
    # 놓기 요청만 있고 모델 기록이 없으면 놓이지 않음
    only_try = [r for r in late if r.get("ev") != "model"]
    assert fj.cart_held(only_try, 341.3)[0] is False
    assert fj.cart_held(_mover(), None)[0] is None


def test_o_in_whole_run_uses_the_original_count_without_the_245_s_cut(tmp_path):
    src = tmp_path / "src"
    mod = src / fj.O_IN_DIR
    mod.mkdir(parents=True)
    # 원본과 같은 서명의 가짜: until을 넘겨받는지 본다
    (mod / "o_in_wait.py").write_text(
        "def cleaner_wait_s(rec, cleaners, until=245.0):\n"
        "    return (999.0 if until == float('inf') else 1.0), [('until', until)]\n", encoding="utf-8")
    run = tmp_path / "run"
    run.mkdir()
    lines = [{"cleaners": ["pode3"]}, {"t": 1.0, "in": "on_robot_state", "args": ["pode3", 0.5, 0.6]},
             {"t": 2.0, "in": "on_robot_state", "args": ["pode1", 0.5, 0.6]}]
    (run / "fleet_record.jsonl").write_text("\n".join(json.dumps(x) for x in lines) + "\n", encoding="utf-8")
    sys.modules.pop("o_in_wait", None)
    total, parts, cover = fj.o_in_whole_run(src, run)
    sys.modules.pop("o_in_wait", None)
    assert total == 999.0 and parts == [("until", float("inf"))]
    assert cover == {"samples": 1, "first_sample_t": 1.0, "last_sample_t": 1.0, "record_first_t": 1.0,
                     "record_last_t": 2.0, "times": [1.0]}


def test_o_in_unobserved_time_counts_start_middle_and_end_gaps():
    times = [11.5 + 0.2 * i for i in range(100)]            # 11.5 .. 31.3, 0.2 s 간격
    # 보지 못한 구간(1 s 넘는 것)마다 양옆에 원본이 버리는 짧은 정지 3 s씩을 더한다(사용자 12-13 (가))
    assert fj.o_in_unobserved(times, 0.0, 31.3) == 11.5 + 6.0          # 기동 중 첫 표본까지
    assert fj.o_in_unobserved(times, 0.0, 341.3) == 11.5 + 6.0 + 310.0 + 6.0   # 기록이 31.3에서 끊김
    holed = [t for t in times if not 15.0 < t < 25.0]                   # 가운데 10 s 비움
    assert abs(fj.o_in_unobserved(holed, 11.5, 31.3) - (10.2 + 6.0)) < 1e-6
    assert fj.o_in_unobserved(times, 11.0, 31.8) == 0.0                 # 1 s 안의 끝 빈틈은 평소 간격
    assert fj.o_in_unobserved([5.0], 0.0, 10.0) is None


def test_o_in_item_fails_when_counted_over_and_is_undetermined_when_gaps_could_hide_a_block():
    assert fj.o_in_item(75.4, 90.1, 11.5 + 6.0) is True     # 12-12 r6pk0 판 1 값
    # Codex 4회차 예: 190 s를 셈, 마지막 2.8 s 정지(원본은 버림) 뒤 1.6 s 못 봄 → 실제 194.4 s일 수 있다
    unobs = fj.o_in_unobserved([0.2 * i for i in range(951)], 0.0, 190.0 + 1.6)
    assert unobs == 1.6 + 6.0 and fj.o_in_item(185.0, 190.0, unobs) is None
    assert fj.o_in_item(75.4, 200.0, 0.0) is False          # 245 s 뒤에 막힘
    assert fj.o_in_item(195.0, 195.0, 0.0) is False
    assert fj.o_in_item(75.4, 90.1, 150.0) is None          # 보지 못한 시간이 막힘을 숨길 수 있음
    assert fj.o_in_item(75.4, 90.1, None) is None
    assert fj.o_in_item(None, 90.1, 0.0) is None


def _ev(t, code, robot, detail=""):
    return {"t": t, "out": "EventOut", "level": "WARN", "code": code, "detail": detail, "robot": robot}


def _order(t, robot, mode, end_node, stitch=""):
    return {"t": t, "out": "MoveOrderCmd", "robot": robot, "stitch_node": stitch,
            "base": [{"seq_id": 1, "mode": mode, "end_node": end_node}]}


def test_dock_exit_check_needs_a_fixed_leg_and_leaving_the_dock_after_each_plan_fail():
    # 사건이 없으면 지킴(기록 0건)
    ok, rec = fj.dock_exit_check([_order(5.0, "pode1", "nav_goal", "M_E")])
    assert ok is True and rec == []
    good = [_ev(100.0, "DOCK_EXIT_PLAN_FAIL", "pode1", "W->M_E shut for it"), _ev(100.0, "REROUTE", "pode1"),
            _order(99.0, "pode1", "nav_goal", "M_E"),            # 사건 앞 명령은 보지 않는다
            _order(100.2, "pode2", "nav_goal", "Q1"),            # 다른 로봇
            _order(100.5, "pode1", "follow_path", "W_X"),
            _ev(104.0, "DOCK_EXIT_REOPENED", "pode1", "W->M_E left W")]
    ok, rec = fj.dock_exit_check(good)
    assert ok is True and rec[0]["fresh_orders"] == [["follow_path", "W_X"]] and rec[0]["left_dock"] is True
    # 다음 명령이 다시 계획기 다리
    bad_leg = [r if not (r.get("out") == "MoveOrderCmd" and r["t"] == 100.5) else _order(100.5, "pode1", "nav_goal", "M_E")
               for r in good]
    assert fj.dock_exit_check(bad_leg)[0] is False
    # 도크를 떠나지 못하고 기한으로 다시 열림
    timeout = [r if r.get("code") != "DOCK_EXIT_REOPENED" else _ev(130.0, "DOCK_EXIT_REOPENED", "pode1", "W->M_E after 30 s")
               for r in good]
    assert fj.dock_exit_check(timeout)[0] is False
    # 그 뒤 명령이 없음
    assert fj.dock_exit_check([r for r in good if not (r.get("out") == "MoveOrderCmd" and r["t"] > 100)])[0] is False


def test_dock_front_value_line_is_checked_per_scene():
    pc = "params diff {{}}\nparams clean_avoid True\nparams dock_front {}\n"
    assert fj.dock_front_ok(pc.format("True"), "dock")[0] is True
    assert fj.dock_front_ok(pc.format("False"), None)[0] is True
    assert fj.dock_front_ok(pc.format("False"), "s2")[0] is True
    assert fj.dock_front_ok(pc.format("False"), "dock")[0] is False
    assert fj.dock_front_ok(pc.format("True"), None)[0] is False
    assert fj.dock_front_ok("params diff {}\n", "dock")[0] is False


def test_dock_scene_params_match_ignores_only_dock_front():
    want = {"diff": {"dock_front": [True, False], "clean_avoid": [False, True], "dock_exit_replan": [False, True]}}
    got_dock = 'params diff {"clean_avoid": [false, true], "dock_exit_replan": [false, true]}\n'
    assert fj.params_match(got_dock, want, scene="dock")[0] is True
    assert fj.params_match(got_dock, want)[0] is False          # 1 ~ 5판은 dock_front 차이가 있어야
    worse = 'params diff {"dock_exit_replan": [false, true]}\n'
    assert fj.params_match(worse, want, scene="dock")[0] is False


def test_final_has_a_dock_group(tmp_path):
    h4 = tmp_path / "h4"
    for n, v in ((1, "PASS"), (2, "PASS"), (3, "PASS"), (4, "PASS"), (5, "PASS"), (6, "PASS"), (7, "FAIL")):
        d = h4 / f"{n}_on"
        d.mkdir(parents=True)
        (d / "fh4.json").write_text(json.dumps({"verdict": v, "items": {}}), encoding="utf-8")
    out = fj.final(h4)
    assert out["plain"]["decision"] == "PASS" and out["cart"]["decision"] == "PASS"
    assert out["dock"]["decision"] == "FAIL" and out["dock"]["runs"] == {6: "PASS", 7: "FAIL"}


def test_dock_exit_check_sees_every_fresh_order_until_the_robot_leaves():
    ev = [_ev(100.0, "DOCK_EXIT_PLAN_FAIL", "pode1", "W->M_E shut for it")]
    left = [_ev(110.0, "DOCK_EXIT_REOPENED", "pode1", "W->M_E left W")]
    # 첫 명령은 고정 길이지만 떠나기 전 새 명령(이음 없음)이 계획기 다리: 못 지킴
    swap = ev + [_order(100.5, "pode1", "follow_path", "W_X"), _order(104.0, "pode1", "nav_goal", "M_E")] + left
    assert fj.dock_exit_check(swap)[0] is False
    # 떠나기 전 이어 붙인 명령(stitch_node 있음)은 출구 다리가 아니므로 보지 않는다
    stitch = ev + [_order(100.5, "pode1", "follow_path", "W_X"), _order(104.0, "pode1", "nav_goal", "Q2", stitch="O_X")] + left
    ok, rec = fj.dock_exit_check(stitch)
    assert ok is True and rec[0]["fresh_orders"] == [["follow_path", "W_X"]]
    # 떠난 뒤의 명령만 있음: 어떤 명령으로 떠났는지 모른다
    late = ev + left + [_order(111.0, "pode1", "follow_path", "W_X")]
    assert fj.dock_exit_check(late)[0] is False


def _lap_ev(t, robot, code, detail=""):
    return {"time_s": str(t), "level": "INFO", "source": robot, "code": code, "detail": detail}


def test_cleaner_moving_in_the_last_row_passes_when_its_laps_end_after_that_row():
    # 12-14 마지막 H4 1판: 판이 pode3 CLEAN_LAPS_END(360.212) 순간 끝나 robots.csv 마지막 줄(360.056)이 MOVING이었다
    rows = _end_rows(t=360.5, states=("IDLE", "IDLE", "MOVING"))
    ev = [_lap_ev(360.212, "pode3", "CLEAN_LAPS_END", "1 laps done, stays at P-1")]
    ok, why, rec = fj.end_state(rows, [], ev)
    assert ok is True and why == []
    assert rec["pode3"]["idle_by"].startswith("CLEAN_LAPS_END at 360.212")
    # 사건이 없거나, 사건 뒤에 또 움직인 줄이 있거나, 다른 로봇의 사건이면 지금처럼 불합격
    assert fj.end_state(rows, [], [])[0] is False
    later = rows + [_r(361.0, "pode3", "MOVING")]
    assert fj.end_state(later, [], ev)[0] is False
    assert fj.end_state(rows, [], [_lap_ev(360.212, "pode2", "CLEAN_LAPS_END")])[0] is False
    # 운반 로봇은 이 예외가 없다
    rows = _end_rows(t=360.5, states=("MOVING", "IDLE", "IDLE"))
    assert fj.end_state(rows, [], [_lap_ev(360.212, "pode1", "CLEAN_LAPS_END")])[0] is False
    # 사건이 판 끝보다 FRESH_S 넘게 이르면(그 뒤 줄이 없을 리 없다) 받지 않는다
    rows = _end_rows(t=100.0, states=("IDLE", "IDLE", "IDLE"))[:2] + [_r(80.0, "pode3", "MOVING")]
    assert fj.end_state(rows, [], [_lap_ev(80.5, "pode3", "CLEAN_LAPS_END")])[0] is False
    # 사건이 마지막 줄보다 한참 늦으면(판 끝은 사건까지 넣어 잡는다) 받지 않고, 운반 로봇의 오래된 줄도 늦은 끝으로 걸린다
    rows = _end_rows(t=100.5, states=("IDLE", "IDLE", "MOVING"))
    ok, why, rec = fj.end_state(rows, [], [_lap_ev(200.0, "pode3", "CLEAN_LAPS_END")])
    assert ok is False and "pode3: ends MOVING" in why and any(w.startswith("pode1: last row") for w in why)
    assert rec["end_t"] == 200.0
    # 끝 사건 뒤에 그 로봇의 다른 사건(새 바퀴 등)이 있으면 받지 않는다
    rows = _end_rows(t=100.5, states=("IDLE", "IDLE", "MOVING"))
    ev = [_lap_ev(101.0, "pode3", "CLEAN_LAPS_END"), _lap_ev(102.0, "pode3", "CLEAN_SENT", "line 0 to clean_line_0")]
    assert fj.end_state(rows, [], ev)[0] is False
    # 같은 시각의 CLEAN_LAP_DONE은 끝 사건 앞에 찍혀도 된다
    ev = [_lap_ev(101.0, "pode3", "CLEAN_LAP_DONE"), _lap_ev(101.0, "pode3", "CLEAN_LAPS_END")]
    assert fj.end_state(rows, [], ev)[0] is True


class _FakeParams:
    """read_params 대역: 노드마다 선언된 파라미터. 하나라도 선언 안 됐으면 빈 답(rclcpp ParameterService와 같다)."""

    def __init__(self, declared):
        self.declared, self.asked = declared, []

    def __call__(self, node, node_name, names, wait_s):
        self.asked.append((node_name, tuple(names)))
        have = self.declared.get(node_name, {})
        if not all(n in have for n in names):
            return None, f"{node_name}: 0 of {len(names)} parameters answered"
        return {n: have[n] for n in names}, ""


def test_ctl_probe_asks_the_block_params_only_where_the_block_is_loaded(tmp_path):
    tree = tmp_path / cp.PLAIN_TREE
    tree.write_text('<x default_controller="FollowPath"/><x default_controller="FollowPathGoal"/>', encoding="utf-8")
    fake = _FakeParams({"/pode3/controller_server": {"controller_plugins": BASE},
                        "/pode3/bt_navigator": {"default_nav_to_pose_bt_xml": str(tree)}})
    rec = cp.read_robot(None, "pode3", A3G, 1.0, read=fake)
    assert "why" not in rec and rec["controller_plugins"] == BASE and rec.get("goal_plugin") is None
    assert all(f"{A3G}." not in n for _, names in fake.asked for n in names)
    assert cp.check_robot(rec, A3G, False) == (True, "")
    fake = _FakeParams({"/pode1/controller_server": {"controller_plugins": BASE + [A3G],
                                                      f"{A3G}.plugin": "nav2_mppi_controller::MPPIController",
                                                      f"{A3G}.vx_max": 0.12}})
    rec = cp.read_robot(None, "pode1", A3G, 1.0, read=fake)
    assert rec["goal_plugin"] and rec["goal_vx_max"] == 0.12 and "why" in rec   # 트리는 못 읽음
    assert cp.check_robot(rec, A3G, True)[0] is None


def test_read_params_waits_for_a_full_answer_then_gives_up_without_crashing():
    answers = [[], ["a"], ["a", "b"]]
    t = [0.0]

    def clock():
        return t[0]

    def sleep(s):
        t[0] += s

    got, why = cp.read_params(None, "/n", ["x", "y"], 10.0, ask=lambda names: answers.pop(0),
                              sleep=sleep, clock=clock)
    assert got == {"x": "a", "y": "b"} and why == ""
    got, why = cp.read_params(None, "/n", ["x", "y"], 5.0, ask=lambda names: [], sleep=sleep, clock=clock)
    assert got is None and "0 of 2" in why
    got, why = cp.read_params(None, "/n", ["x"], 5.0, ask=lambda names: None, sleep=sleep, clock=clock)
    assert got is None and "no reply" in why
    # 묻기 자체가 시간을 쓰면(답 없음 15 s) 마감을 넘겨 다시 묻지 않는다
    t[0], n = 0.0, [0]

    def slow(names):
        n[0] += 1
        t[0] += 15.0
        return None
    got, why = cp.read_params(None, "/n", ["x"], 20.0, ask=slow, sleep=sleep, clock=clock)
    assert got is None and n[0] == 2 and t[0] <= 20.0 + 15.0 + 2.0
    assert got is None and "no reply" in why
