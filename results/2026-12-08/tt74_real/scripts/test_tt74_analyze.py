"""tt74_analyze.py의 ROS 없는 부분 시험: 요약 줄 · 판 기록 · 메모 읽기, D1 bag 확인, 구간 값 모으기, F1 기록.
  python3 -m pytest -q results/2026-12-08/tt74_real/scripts/test_tt74_analyze.py
"""
import sys
from pathlib import Path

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
    main, wins, lost = ta.split_link_lost(rows, w)
    assert [r["idx"] for r in main] == ["0", "1"] and wins == w and [r["idx"] for r in lost] == ["2"]
    # goal이 로봇에 닿아 bag에 창이 하나 더 있어도(끝이 없을 수 있다) 앞 구간은 그대로
    main, wins, lost = ta.split_link_lost(rows, w + [(10.0, None, None)])
    assert wins == w and len(main) == 2 and len(lost) == 1
    row = ta.link_lost_row({"idx": "2", "pair": "1", "controller": "FollowPathMPPI_G", "leg": "to_oout",
                            "status": "LINK_LOST", "counted": "1", "redo_of": "", "cli_s": ""})
    assert row["link_lost"] is True and row["data_ok"] is False and row["counted"] is True
    assert row["status"] == "LINK_LOST" and row["compute_ms"] == []
