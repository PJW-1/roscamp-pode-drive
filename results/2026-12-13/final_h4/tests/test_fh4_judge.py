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
    assert rec == [{"t": 55.0, "stand_s": 15.0, "self_resolved": True, "next_clean_event": "CLEAN_SENT"}]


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
