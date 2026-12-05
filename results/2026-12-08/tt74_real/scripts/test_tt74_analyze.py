"""tt74_analyze.py의 ROS 없는 부분 시험: 요약 줄 · 판 기록 · 메모 읽기, D1 bag 확인, 구간 값 모으기, F1 기록.
  python3 -m pytest -q results/2026-12-08/tt74_real/scripts/test_tt74_analyze.py
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tt74_analyze as ta  # noqa: E402
import tt74_judge as tj  # noqa: E402

LOG = """[component_container-1] [WARN] [1765000000.100] [pode2.controller_server]: delay_comp FollowPathMPPI_G: calls=900 predicted=880 unknown_cmd=4 stamp_bad=0 horizon_ms_mean=55.0 dyaw_abs_mean=0.0100 predict_us_mean=7.5 predict_us_max=120.0 predict_over_500us=0
[component_container-1] [WARN] [1765000000.100] [pode2.controller_server]: delay_comp_settle FollowPathMPPI_G: handoffs=12 settles=11 timeouts=2 blocked=0 wait_s_mean=0.210 wait_s_max=0.400 w_start_abs_mean=0.500 w_end_abs_mean=0.100
"""


def test_summary_lines_are_read():
    s = ta.parse_summary(LOG)
    assert s["calls"] == 900 and s["predict_us_mean"] == 7.5 and s["predict_over_500us"] == 0
    st = ta.parse_settle(LOG)
    assert st == {"handoffs": 12, "settles": 11, "timeouts": 2, "blocked": 0, "wait_s_mean": 0.21, "wait_s_max": 0.4,
                  "w_start_abs_mean": 0.5, "w_end_abs_mean": 0.1}
    assert ta.parse_summary("nothing") is None and ta.parse_settle("nothing") is None


def test_run_log_flags():
    ok = "x 2.2절 파라미터 확인: 정착 True\n줄자 0.010 0.000 m, amcl-십자 0.010 0.000 m, 차이 0.000 0.000 m (0.05 m 안)\n"
    assert ta.run_flags(ok) == {"param_ok": True, "over_slow_stop": False, "d2": "ok"}
    bad = "2.2절 파라미터가 다르다: X\n멈춤: MPPI 호출이 50 ms를 넘었다(...)\n... D2: 0.05 m 넘음 -> ...\n"
    assert ta.run_flags(bad) == {"param_ok": False, "over_slow_stop": True, "d2": "bad"}
    assert ta.run_flags("") == {"param_ok": None, "over_slow_stop": False, "d2": "unknown"}


def test_note_codes_map_to_both_legs_of_a_pair():
    got = ta.note_codes([{"legs": "3;4", "code": "D4"}, {"legs": "4", "code": "S2"}])
    assert got == {"3": {"D4"}, "4": {"D4", "S2"}}


def test_board_cpu_mean_uses_board_rows_only():
    rows = [{"kind": "board", "cpu_pct": "50"}, {"kind": "proc", "cpu_pct": "300"}, {"kind": "board", "cpu_pct": "70"}]
    assert ta.board_cpu_mean(rows) == 60.0 and ta.board_cpu_mean([]) is None


def still(t):
    return (0.0, 0.0, 0.0)


def moving(t):
    return (0.2 * t, 0.0, 0.0)


def test_d1_needs_an_amcl_jump_without_odom_motion():
    amcl = [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.9, 0.15, 0.0), (2.0, 0.15, 0.0)]
    assert len(ta.d1_jumps(amcl, still, 0.0, 3.0)) == 2  # (0, 0.9) · (0.5, 0.9)
    assert ta.d1_jumps(amcl, moving, 0.0, 3.0) == []  # odom도 0.18 m 움직였다
    assert ta.d1_jumps(amcl, still, 1.0, 3.0) == []  # 창 밖
    slow = [(0.0, 0.0, 0.0), (1.5, 0.15, 0.0)]
    assert ta.d1_jumps(slow, still, 0.0, 3.0) == []  # 1 s보다 느린 변화
    exact = [(0.0, 0.0, 0.0), (1.0, 0.10, 0.0)]
    assert ta.d1_jumps(exact, still, 0.0, 3.0) == []  # 0.10 m는 넘지 않음


def _legs():
    base = {"status": "SUCCEEDED", "counted": "1", "redo_of": "", "cli_s": "30.0", "selection_ok": True,
            "rot_odom_s": 3.0, "stall_far_s": 0.0, "missed": 0}
    return [{**base, "idx": "0", "pair": "0", "controller": "FollowPathGoal", "leg": "start", "counted": "0",
             "t0": 0.0, "t1": 10.0},
            {**base, "idx": "1", "pair": "1", "controller": "FollowPathMPPI_G", "leg": "to_e3", "t0": 12.0, "t1": 40.0},
            {**base, "idx": "2", "pair": "1", "controller": "FollowPathMPPI_G", "leg": "to_oout", "t0": 42.0,
             "t1": 70.0}]


def test_assemble_r1_puts_handoffs_compute_notes_and_d1_into_legs():
    hand = [{"t_bag": 15.0, "class": "overshoot", "c_wobble": 1, "w_odom_h": 0.9, "overshoot_size": 0.4},
            {"t_bag": 20.0, "class": "attach", "c_wobble": 0, "w_odom_h": 0.1, "overshoot_size": 0.0},
            {"t_bag": 50.0, "class": "slow", "c_wobble": 0, "w_odom_h": 0.2, "overshoot_size": 0.0}]
    comp = [(13.0, 8.0), (13.05, 30.0), (45.0, 9.0), (80.0, 99.0)]
    amcl = [(50.0, 0.0, 0.0), (50.5, 0.2, 0.0)]
    notes = [{"legs": "1;2", "code": "D1"}, {"legs": "1;2", "code": "S2"}]
    settle = [None, {"reint_s": 0.4, "settle_s": 0.3, "settle_n": 1, "settle_cmd_n": 6},
              {"reint_s": 0.0, "settle_s": 0.0, "settle_n": 0, "settle_cmd_n": 0}]
    hes = [{"hes_s": 0.0, "low_v_s": 0.0}, {"hes_s": 0.2, "low_v_s": 0.1}, {"hes_s": 0.3, "low_v_s": 0.0}]
    flags = {"param_ok": True, "over_slow_stop": False, "d2": "ok"}
    s = ta.assemble_r1("A1", "1208_A1", _legs(), hand, comp, amcl, still, notes, settle, hes, flags,
                       ta.parse_summary(LOG), ta.parse_settle(LOG), 950, 61.0, {"takeovers": 0})
    a, b = s["legs"][1], s["legs"][2]
    assert (a["q1_overshoot"], a["q4_wobble"], a["n_handoff"]) == (1, 1, 2)
    assert a["compute_ms"] == [8.0, 30.0] and b["compute_ms"] == [9.0]
    assert a["s2"] and a["d1_note"] and not a["d1_bag"] and b["d1_bag"]
    assert a["reint_s"] == 0.4 and s["legs"][0]["reint_s"] is None
    assert s["settle_cmd_n"] == 6 and s["handoff_bag_total"] == 3 and s["compute_count_g"] == 4
    assert s["legs"][0]["counted"] is False and a["counted"] is True
    # 판정 스크립트가 그대로 읽는다
    assert tj.stack_valid(s) == []
    kept, dropped, _ = tj.counted_legs(s)
    assert [x["idx"] for x in kept] == [1, 2]  # 접촉(S2)이 있어 D1이라도 버리지 않는다
    assert dropped == []


def test_first_call_record_counts_calls_1_to_4_and_two_w_times():
    comp = [(10.0, 30.0), (10.05, 5.0), (10.1, 26.0), (10.15, 4.0), (10.2, 40.0),  # 넘겨받음 1(창 안)
            (20.0, 3.0), (20.05, 3.0),  # 넘겨받음 2(창 안)
            (90.0, 50.0)]  # 창 밖
    hand = [{"t_bag": 10.3, "w_odom_h": 0.9}, {"t_bag": 20.1, "w_odom_h": -0.2}, {"t_bag": 95.0, "w_odom_h": 2.0}]
    f1 = ta.first_call_record(comp, hand, lambda t: 1.0 if t < 15 else 0.1, [(5.0, 30.0)])
    assert f1["takeovers"] == 2 and f1["over25_1_4"] == 2
    assert f1["rows"][0]["calls_1_4"] == [30.0, 5.0, 26.0, 4.0]
    assert f1["w_first_call"]["n"] == 2 and f1["w_first_call"]["ge_0_8"] == 0.5
    assert f1["w_first_v"]["n"] == 2 and abs(f1["w_first_v"]["mean"] - 0.55) < 1e-9


# ---- Codex 1회차 지적(12-05) ----
def test_assemble_r1_marks_d6_from_the_notes():
    flags = {"param_ok": True, "over_slow_stop": False, "d2": "ok"}
    hes = [{"hes_s": 0.0, "low_v_s": 0.0}] * 3
    s = ta.assemble_r1("A1", "1208_A1", _legs(), [], [], [], still, [{"legs": "1;2", "code": "D6"}], [None] * 3, hes,
                       flags, None, None, 0, None, {"takeovers": 0})
    assert [x["d6_note"] for x in s["legs"]] == [False, True, True]


def _order_g_launch_target(tag):
    """order_g.sh DRY가 launch 로그를 놓는 이름(판 폴더 robot/ 아래)."""
    import os
    import re
    import subprocess
    env = {k: v for k, v in os.environ.items() if k not in ("TAG", "CTL", "DRY")}
    env.update(DRY="1", TAG=tag, CTL="G", MPPI_G_SETTLE="1", MPPI_G_REGEN="0")
    run = subprocess.run(["bash", str(HERE / "order_g.sh")], capture_output=True, text=True, env=env, timeout=60)
    assert run.returncode == 0, run.stdout + run.stderr
    found = [m.group(1) for m in re.finditer(r"^\[pc\] cp -f \S+ \S*/robot/(launch_\S+\.log)$", run.stdout, re.M)]
    assert len(found) == 1, run.stdout
    return found[0]


def test_order_record_reads_the_launch_log_where_order_g_puts_it(tmp_path):
    name = _order_g_launch_target("1209_A1_o2_G")
    assert ta.order_launch_log(tmp_path / "robot", "1209_A1_o2_G").name == name
    (tmp_path / "robot").mkdir()
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / name).write_text(LOG, encoding="utf-8")
    (tmp_path / "runs" / "run_1209_A1_o2_G.log").write_text("x 2.2절 파라미터 확인: 정착 True, regen False\n",
                                                           encoding="utf-8")
    row = {"controller": "G", "order_tag": "1209_A1_o2_G", "shipped_at_p1": "y", "board_empty": "y", "stopped": "0"}
    o = ta.order_record(row, tmp_path, [], ["SUCCEEDED", "SUCCEEDED"], [0.0, 1.0], [9.0, 10.0], 880, 900)
    assert o["summary"]["calls"] == 900 and o["settle_summary"]["settles"] == 11
    assert o["param_ok"] is True and o["pred_count"] == 880 and o["compute_count_g"] == 900
    assert o["goal_status"] == ["SUCCEEDED", "SUCCEEDED"] and o["order_tag"] == "1209_A1_o2_G"
    # 판정이 그대로 읽는다: 유효하고 C2를 안다
    assert tj.g_process_valid(o) == [] and tj.c2_check([o["summary"]])[0] is True


def test_order_record_without_its_launch_log_has_no_summary(tmp_path):
    (tmp_path / "runs").mkdir()
    row = {"controller": "G", "order_tag": "x_o1_G", "shipped_at_p1": "y", "board_empty": "y", "stopped": "0"}
    o = ta.order_record(row, tmp_path, [], ["SUCCEEDED"], [0.0], [], 0, 0)
    assert o["summary"] is None and o["settle_summary"] is None and o["param_ok"] is None


# ---- Codex 2회차(12-05) ----
def test_window_stall_is_none_without_odom():
    assert ta.window_stall([]) is None
    truth = [(t * 0.5, 1.0, 1.0) for t in range(30)]  # 15 s 동안 그 자리
    assert ta.window_stall(truth) is not None


def test_a_link_lost_last_leg_does_not_break_the_attach():
    rows = [{"idx": "0", "status": "SUCCEEDED"}, {"idx": "1", "status": "SUCCEEDED"},
            {"idx": "2", "status": "LINK_LOST"}]
    w = [(0.0, 5.0, 4), (6.0, 9.0, 4)]
    main, wins, lost, lost_w = ta.split_link_lost(rows, w)
    assert [r["idx"] for r in main] == ["0", "1"] and wins == w and [r["idx"] for r in lost] == ["2"]
    assert lost_w == [None]
    # goal이 로봇에 닿아 bag에 창이 하나 더 있어도(끝이 없을 수 있다) 앞 구간은 그대로
    main, wins, lost, lost_w = ta.split_link_lost(rows, w + [(10.0, None, None)])
    assert wins == w and len(main) == 2 and len(lost) == 1 and lost_w == [(10.0, None, None)]
    row = ta.link_lost_row({"idx": "2", "pair": "1", "controller": "FollowPathMPPI_G", "leg": "to_oout",
                            "status": "LINK_LOST", "counted": "1", "redo_of": "", "cli_s": ""})
    assert row["link_lost"] is True and row["data_ok"] is False and row["counted"] is True
    assert row["status"] == "LINK_LOST" and row["compute_ms"] == []


# ---- Codex 3회차(12-05) ----
LOST = {"idx": "3", "pair": "1", "controller": "FollowPathMPPI_G", "leg": "to_oout", "goal_x": "0.18",
        "goal_y": "0.62", "status": "LINK_LOST", "counted": "1", "redo_of": "", "cli_s": ""}


@pytest.mark.parametrize("st, name", [(5, "CANCELED"), (6, "ABORTED")])
def test_a_link_lost_leg_whose_goal_ended_badly_in_the_bag_carries_that_end(st, name):
    # 5절: 시간 초과 · 확인된 실패는 통신 문제(D5)와 겹쳐도 버리지 않는다. bag의 끝 상태를 판정에 넘긴다
    row = ta.link_lost_row(LOST, (10.0, 40.0, st), 0.0)
    assert row["status"] == name and row["link_lost"] is True and (row["t0"], row["t1"]) == (10.0, 40.0)
    assert "S1" in tj.failed(row)
    kept, dropped, _ = tj.counted_legs({"tag": "t", "legs": [row]})
    assert kept == [row] and dropped == []


def test_a_link_lost_leg_that_stalled_in_the_bag_is_a_stall():
    row = ta.link_lost_row(LOST, (10.0, None, None), 12.0)
    assert row["status"] == "LINK_LOST" and row["stall_far_s"] == 12.0
    assert tj.failed(row) == ["S3"]


@pytest.mark.parametrize("win, stall", [(None, None), ((10.0, 40.0, 4), 0.0), ((10.0, None, None), 3.0)])
def test_a_link_lost_leg_without_failure_evidence_is_still_dropped(win, stall):
    row = ta.link_lost_row(LOST, win, stall)
    assert row["status"] == "LINK_LOST" and tj.failed(row) == []
    kept, dropped, _ = tj.counted_legs({"tag": "t", "legs": [row]})
    assert kept == [] and [d["discard"] for d in dropped] == ["D5"]


def _rows4():
    # 출발(→A), A→B, B→A는 끝났고 B로 가던 구간 3에서 연결이 끊겼다
    a, b = ("0.18", "0.62"), ("0.64", "0.24")
    return [{"idx": "0", "status": "SUCCEEDED", "goal_x": a[0], "goal_y": a[1]},
            {"idx": "1", "status": "SUCCEEDED", "goal_x": b[0], "goal_y": b[1]},
            {"idx": "2", "status": "SUCCEEDED", "goal_x": a[0], "goal_y": a[1]},
            {"idx": "3", "status": "LINK_LOST", "goal_x": b[0], "goal_y": b[1]}]


def _end_xy(t):
    # 창 끝마다 로봇이 선 자리: 0~5 s는 A, 6~9 s는 B, 10~15 s는 A, 16~20 s는 B(끊긴 goal이 로봇에서는 끝까지 감)
    return (0.18, 0.62) if t < 5.5 or 9.5 < t < 15.5 else (0.64, 0.24)


def test_a_missing_status_before_a_link_lost_goal_does_not_shift_the_legs():
    w = [(0.0, 5.0, 4), (6.0, 9.0, 4), (10.0, 15.0, 4), (16.0, 20.0, 5)]
    rows = _rows4()
    main, wins, lost, _ = ta.split_link_lost(rows, w)
    ta.check_lineup(ta.attach_legs(main, wins), _end_xy)  # 수가 맞으면 그대로 맞는다
    # 구간 1의 status가 bag에서 빠졌다: 창 셋 = 앞 구간 셋과 수가 같지만 한 칸씩 밀린다
    main, wins, lost, lost_w = ta.split_link_lost(rows, [w[0], w[2], w[3]])
    with pytest.raises(SystemExit):
        ta.check_lineup(ta.attach_legs(main, wins), _end_xy)


def test_a_link_lost_goal_that_ended_succeeded_after_a_missing_status_is_caught_by_the_end_pose():
    w = [(0.0, 5.0, 4), (10.0, 15.0, 4), (16.0, 20.0, 4)]  # 구간 1이 빠지고 끊긴 goal은 로봇에서 SUCCEEDED
    main, wins, _, _ = ta.split_link_lost(_rows4(), w)
    with pytest.raises(SystemExit):
        ta.check_lineup(ta.attach_legs(main, wins), _end_xy)


# R2 bag 읽기를 ROS 없이: bagio의 rosbag2 읽기만 가짜로 바꾼다(Poses는 그대로)
def _status_msg(*items):
    return SimpleNamespace(status_list=[SimpleNamespace(goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=[u])),
                                                        status=s) for u, s in items])


def _fake_bagio(monkeypatch, bag):
    import importlib
    import types
    try:
        bagio = importlib.import_module("bagio")
    except ImportError:
        stubs = {"rosbag2_py": {}, "rclpy": {}, "rclpy.serialization": {"deserialize_message": None},
                 "rosidl_runtime_py": {}, "rosidl_runtime_py.utilities": {"get_message": None}}
        for name, attrs in stubs.items():
            mod = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(mod, k, v)
            monkeypatch.setitem(sys.modules, name, mod)
        monkeypatch.delitem(sys.modules, "bagio", raising=False)
        bagio = importlib.import_module("bagio")
        monkeypatch.setitem(sys.modules, "bagio", bagio)
    monkeypatch.setattr(bagio, "read_path", lambda p, want: {k: list(bag.get(k, [])) for k in want})
    monkeypatch.setattr(bagio, "topics_of", lambda p: set(bag))


def test_r2_bag_without_any_odom_is_unsure_not_an_exception(tmp_path, monkeypatch):
    st = "/pode2/navigate_to_pose/_action/status"
    bag = {st: [(1.0, _status_msg((1, 2))), (20.0, _status_msg((1, 4))), (30.0, _status_msg((2, 2))),
                (50.0, _status_msg((2, 4)))],
           "/pode2/FollowPathMPPI_G/compute_ms": [(5.0, SimpleNamespace(data=9.0))]}
    _fake_bagio(monkeypatch, bag)
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "t_o1_G").mkdir(parents=True)
    (tmp_path / "runs" / "orders_t.csv").write_text(
        "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty\n"
        "x,t,A1,1,G,t_o1_G,130,0,y,y\n", encoding="utf-8")
    a = SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1")
    res = ta.analyze_r2(a)
    o = res["orders"][0]
    assert o["goal_status"] == ["SUCCEEDED", "SUCCEEDED"] and o["stall_far_s"] == [None, None]
    assert o["compute_ms"] == [9.0]


# ---- 12-05 오후 Codex 1회차(f5332845 검토) ----
A_XY, B_XY = (0.18, 0.62), (0.64, 0.24)


def _rows2():
    return [{"idx": "0", "status": "SUCCEEDED", "goal_x": "0.18", "goal_y": "0.62"},
            {"idx": "1", "status": "LINK_LOST", "goal_x": "0.64", "goal_y": "0.24"}]


def test_one_leg_before_a_link_lost_goal_whose_status_is_missing_is_caught():
    # 앞 구간 하나(→A)의 status가 bag에서 빠지고 끊긴 goal(→B) 창만 남아 SUCCEEDED로 끝났다: 창 하나 = 앞 구간 하나
    main, wins, lost, lost_w = ta.split_link_lost(_rows2(), [(0.0, 5.0, 4)])
    assert lost_w == [None]
    with pytest.raises(SystemExit):
        ta.check_lineup(ta.attach_legs(main, wins), lambda t: B_XY, lost)
    # 맞물린 경우(창 끝이 A)는 그대로 지나간다
    ta.check_lineup(ta.attach_legs(main, wins), lambda t: A_XY, lost)


def _status(uuid, st):
    return SimpleNamespace(status_list=[SimpleNamespace(goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=[uuid])),
                                                        status=st)])


def _odom(n):
    """odom n개(1 s 간격, 제자리). map→odom tf는 없다."""
    q = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    m = SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.2, y=0.6), orientation=q)),
                        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.0),
                                                                    angular=SimpleNamespace(z=0.0))))
    return [(float(t), m) for t in range(n)]


# 12-05 오후 Codex 2회차(9d6028dc 검토): odom은 있고 map→odom이 없는 bag(n_odom 46)도 같은 길
@pytest.mark.parametrize("n_odom", [0, 46])
def test_r1_bag_without_any_odom_is_unsure_and_keeps_a_canceled_link_lost_leg(tmp_path, monkeypatch, n_odom):
    st = "/pode2/navigate_to_pose/_action/status"
    bag = {st: [(1.0, _status(1, 2)), (10.0, _status(1, 4)), (12.0, _status(2, 2)), (40.0, _status(2, 5))],
           "/pode2/odom": _odom(n_odom)}
    _fake_bagio(monkeypatch, bag)
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "t").mkdir(parents=True)
    (tmp_path / "runs" / "legs_t.csv").write_text(
        "pc_time,tag,stack,idx,pair,controller,leg,goal_x,goal_y,cli_s,status,counted,watch,redo_of\n"
        "x,t,A1,0,0,FollowPathGoal,start,0.18,0.62,9.0,SUCCEEDED,0,ok,\n"
        "x,t,A1,1,1,FollowPathMPPI_G,to_e3,0.64,0.24,,LINK_LOST,1,link_lost,\n", encoding="utf-8")
    res = ta.analyze_r1(SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1"))
    start, lost = res["legs"]
    assert start["rot_odom_s"] is None and start["stall_far_s"] is None and start["data_ok"] is False
    assert lost["status"] == "CANCELED" and lost["link_lost"] is True and lost["stall_far_s"] is None
    assert "S1" in tj.failed(lost)


def test_r2_bag_with_odom_but_no_map_to_odom_is_unsure(tmp_path, monkeypatch):
    st = "/pode2/navigate_to_pose/_action/status"
    bag = {st: [(1.0, _status(1, 2)), (20.0, _status(1, 4)), (30.0, _status(2, 2)), (50.0, _status(2, 4))],
           "/pode2/odom": _odom(60)}
    _fake_bagio(monkeypatch, bag)
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "t_o1_G").mkdir(parents=True)
    (tmp_path / "runs" / "orders_t.csv").write_text(
        "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty\n"
        "x,t,A1,1,G,t_o1_G,130,0,y,y\n", encoding="utf-8")
    o = ta.analyze_r2(SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1"))["orders"][0]
    assert o["goal_status"] == ["SUCCEEDED", "SUCCEEDED"] and o["stall_far_s"] == [None, None]


def test_r2_order_row_without_a_bag_folder_is_marked_not_an_exception(tmp_path, monkeypatch):
    _fake_bagio(monkeypatch, {})
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot").mkdir()
    (tmp_path / "runs" / "orders_t.csv").write_text(
        "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty\n"
        "x,t,A1,1,G,t_o1_G,3,1,n,n\n", encoding="utf-8")
    a = SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1")
    o = ta.analyze_r2(a)["orders"][0]
    assert o["no_bag"] is True and o["goal_status"] == [] and o["order_tag"] == "t_o1_G"


def test_r2_order_row_with_a_folder_in_place_of_its_launch_log_is_still_judged_unsure(tmp_path, monkeypatch):
    """옛 launch 로그 자리에 폴더가 남아도(가드가 띄우기 전에 멈춰 정리가 돌지 않음) 분석이 멈추지 않고 로그 없음으로 본다."""
    _fake_bagio(monkeypatch, {})
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "launch_t_o1_G.log").mkdir(parents=True)
    (tmp_path / "runs" / "run_t_o1_G.log").mkdir()
    (tmp_path / "runs" / "orders_t.csv").write_text(
        "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty\n"
        "x,t,A1,1,G,t_o1_G,3,1,n,n\n", encoding="utf-8")
    a = SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1")
    o = ta.analyze_r2(a)["orders"][0]
    assert o["no_bag"] is True and o["launch_log"] is None and o["settle_summary"] is None


# ---- 12-06 Codex 4회차(db3f33b4 검토) ----
ORDERS_HEAD = "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty\n"
GUARD_STOP = "10:00:00 멈춤: 로봇에 남은 주문 시간 제한(logs/guard_*.pid)이 있는지 모른다(ssh 끝 코드 255, 답 '')\n"


@pytest.mark.parametrize("ctl", ["G", "RPP"])
def test_r2_no_bag_order_stopped_by_the_guard_is_unsure_not_a_c1_failure(tmp_path, monkeypatch, ctl):
    # stopped=1은 50 ms 초과만이 아니라 모든 멈춤(여기서는 띄우기 전 가드 확인)이다. bag 없는 주문은 판정 못 함(결정 ③)
    import test_tt74_judge as tjt
    _fake_bagio(monkeypatch, {})
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot").mkdir()
    otag = f"1209_A1_o9_{ctl}"
    (tmp_path / "runs" / f"run_{otag}.log").write_text(GUARD_STOP, encoding="utf-8")
    (tmp_path / "runs" / "orders_t.csv").write_text(ORDERS_HEAD + f"x,t,A1,9,{ctl},{otag},1,1,n,n\n",
                                                    encoding="utf-8")
    o = ta.analyze_r2(SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1"))["orders"][0]
    assert o["no_bag"] is True and o["over_slow_stop"] is False
    r2 = tjt.r2_all()
    r2[0]["orders"].append(o)
    res = tj.judge(tjt.four(), r2)
    for c in ("ga", "na") if ctl == "RPP" else ("ga",):
        v = res["candidates"][c]
        assert v["verdict"] == "판정 못 함" and not v["fail"], (c, v["fail"], v["unsure"])
        assert any("bag 없는 주문" in u for u in v["unsure"])


def test_r2_order_with_a_bag_keeps_reading_stopped_as_before(tmp_path):
    # bag 있는 주문의 stopped 해석은 바꾸지 않는다(기준을 바꾸는 일이라 보고만 한다)
    (tmp_path / "runs").mkdir()
    row = {"controller": "RPP", "order_tag": "x_o1_RPP", "shipped_at_p1": "y", "board_empty": "y", "stopped": "1",
           "rc": "130"}
    assert ta.order_record(row, tmp_path, [], ["SUCCEEDED"] * 2, [0.0, 0.0], [], 0, 0)["over_slow_stop"] is True


def test_order_whose_old_launch_log_could_not_be_deleted_does_not_read_it(tmp_path):
    # order_g.sh가 PC의 옛 launch 로그를 지우지 못하고 멈췄다: 남은 launch_<TAG>.log의 요약 줄을 이 주문 것으로 읽지 않는다
    (tmp_path / "robot").mkdir()
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "launch_x_o1_G.log").write_text(LOG, encoding="utf-8")
    (tmp_path / "runs" / "run_x_o1_G.log").write_text(
        "x 2.2절 파라미터 확인: 정착 True, regen False\n"
        "x !!! 멈춤: PC의 옛 launch 로그를 지우지 못했다(robot/launch_x_o1_G.log 등). 끝 코드 3 !!!\n", encoding="utf-8")
    row = {"controller": "G", "order_tag": "x_o1_G", "shipped_at_p1": "y", "board_empty": "y", "stopped": "1"}
    o = ta.order_record(row, tmp_path, [], ["SUCCEEDED"] * 2, [0.0, 0.0], [9.0], 880, 900)
    assert o["summary"] is None and o["settle_summary"] is None and o["launch_log"] is None


def test_order_that_ended_with_the_delete_stop_code_does_not_read_its_launch_log_even_without_the_log_line(tmp_path):
    # 판 기록에 지우기 실패 줄을 쓰지 못했어도(run 로그 자리가 막힘) 끝 코드 3(orders csv)이면 남은 launch 로그를 읽지 않는다
    (tmp_path / "robot").mkdir()
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "launch_x_o1_G.log").write_text(LOG, encoding="utf-8")
    row = {"controller": "G", "order_tag": "x_o1_G", "shipped_at_p1": "y", "board_empty": "y", "stopped": "1",
           "rc": "3"}
    o = ta.order_record(row, tmp_path, [], ["SUCCEEDED"] * 2, [0.0, 0.0], [9.0], 880, 900)
    assert o["summary"] is None and o["settle_summary"] is None and o["launch_log"] is None


@pytest.mark.parametrize("code, key", [("S2", "S2_r1"), ("S4", "S4_r1")])
def test_a_note_on_a_link_lost_leg_without_bag_evidence_makes_it_a_failure(tmp_path, monkeypatch, code, key):
    # 끊긴 구간에 적은 접촉(S2) · 판정 개입(S4)은 버리지 않는다: bag에 끝 상태 · 멈춤이 없어도 실패(실패가 판정 못 함을 이긴다)
    import test_tt74_judge as tjt
    st = "/pode2/navigate_to_pose/_action/status"
    _fake_bagio(monkeypatch, {st: [(1.0, _status(1, 2)), (10.0, _status(1, 4))]})
    (tmp_path / "runs").mkdir()
    (tmp_path / "robot" / "t").mkdir(parents=True)
    (tmp_path / "runs" / "legs_t.csv").write_text(
        "pc_time,tag,stack,idx,pair,controller,leg,goal_x,goal_y,cli_s,status,counted,watch,redo_of\n"
        "x,t,A1,0,0,FollowPathGoal,start,0.18,0.62,9.0,SUCCEEDED,0,ok,\n"
        "x,t,A1,1,1,FollowPathMPPI_G,to_e3,0.64,0.24,,LINK_LOST,1,link_lost,\n", encoding="utf-8")
    (tmp_path / "runs" / "notes_t.csv").write_text(
        f"pc_time,tag,stack,pair,legs,code,text\nx,t,A1,1,1,{code},진열대에 스침\n", encoding="utf-8")
    lost = ta.analyze_r1(SimpleNamespace(ns="/pode2", dir=tmp_path, tag="t", stack="A1"))["legs"][-1]
    assert lost["link_lost"] is True and lost["status"] == "LINK_LOST" and lost["stall_far_s"] is None
    assert tj.failed(lost) == [code]
    a1 = tjt.stack("A1")
    a1["legs"].append({**lost, "idx": 13, "pair": 6})
    v = tj.judge(tjt.four(A1=a1), tjt.r2_all())["candidates"]["ga"]
    assert key in v["fail"] and v["verdict"] == "탈락" and v["dropped"] == []
