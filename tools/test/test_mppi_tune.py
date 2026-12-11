import math
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))

import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import mppi_tune as tune  # noqa: E402
import shim_metrics as sm  # noqa: E402

SCENES = ROOT / "docs" / "mppi_sim_tune_2026-12-02"


# ---- 장면 ----
def test_scenes_load_with_their_legs():
    legs = {p.stem: [leg["name"] for leg in mv.legs_of(mv.load(p))] for p in SCENES.glob("*.yaml")}
    assert legs == {"oe3": ["to_e3", "to_oout"], "e3_side": ["side5", "side7", "side9"],
                    "e3_box": ["to_e3", "to_oout"]}


def test_e3_side_starts_sit_beside_the_goal_with_the_goal_heading():
    cfg = mv.load(SCENES / "e3_side.yaml")
    for leg, side in zip(mv.legs_of(cfg), (0.05, 0.07, 0.09), strict=True):
        s, g = leg["start"], leg["goal"]
        assert leg["teleport"] and s["yaw_deg"] == g["yaw_deg"]
        th = math.radians(g["yaw_deg"])
        dx, dy = g["x"] - s["x"], g["y"] - s["y"]
        ahead = dx * math.cos(th) + dy * math.sin(th)
        left = -dx * math.sin(th) + dy * math.cos(th)
        assert ahead == pytest.approx(0.20, abs=1e-3)
        assert left == pytest.approx(side, abs=1e-3)  # goal이 몸 왼쪽
        assert math.hypot(dx, dy) < 0.25


def test_oe3_second_leg_chains_from_the_first_goal():
    first, second = mv.legs_of(mv.load(SCENES / "oe3.yaml"))
    assert second["chain"] and second["start"] == first["goal"] and second["goal"] == first["start"]


def test_a_config_without_legs_has_one_leg():
    assert mv.legs_of({"start": {"x": 0}, "goal": {"x": 1}}) == [
        {"name": "", "start": {"x": 0}, "goal": {"x": 1}}]


@pytest.mark.parametrize("legs, word", [
    ([{"name": "a", "start": {}}], "goal"),
    ([{"name": "a", "start": {}, "goal": {}, "chain": True}], "first"),
    ([{"name": "a", "start": {}, "goal": {}},
      {"name": "a", "start": {}, "goal": {}}], "new identifier"),
    ([{"name": "a", "start": {}, "goal": {}},
      {"name": "b", "start": {}, "goal": {}, "chain": True, "teleport": True}], "combined"),
])
def test_bad_legs_are_refused(legs, word):
    with pytest.raises(ValueError, match=word):
        mv.legs_of({"legs": legs})


# ---- 후보 ----
def test_candidates_copy_l1_with_timing_and_change_only_their_values():
    data = yaml.safe_load(tune.render(["L1", "S_dis015", "G_noangle+S_once"]))
    body = data["controller_server"]["ros__parameters"]
    names = ["FollowPathMPPI_L1", "FollowPathMPPI_S_dis015", "FollowPathMPPI_G_noangle_S_once"]
    assert body["controller_plugins"][-3:] == names
    base = body["FollowPathMPPI_L1"]
    assert (base["batch_size"], base["time_steps"], base["model_dt"]) == (500, 56, 0.05)
    assert base["primary_controller"] == tune.TIMING_SHIM
    assert base["timed_controller"] == tune.MPPI_PLUGIN and base["vx_max"] == 0.12
    dis = body["FollowPathMPPI_S_dis015"]
    assert dis["angular_disengage_threshold"] == 0.15
    assert {k: v for k, v in dis.items() if k != "angular_disengage_threshold"} == base
    combo = body["FollowPathMPPI_G_noangle_S_once"]
    assert combo["GoalAngleCritic"]["enabled"] is False and combo["rotate_to_heading_once"] is True
    assert base["GoalAngleCritic"]["enabled"] is True and "rotate_to_heading_once" not in base


def test_a4_candidates_change_only_wz_std_or_the_path_angle_critic():
    # 12-03 A4 원인 가르기(docs/mppi_a4_criteria_2026-12-03.md): E = wz_std 0.2, P = PathAngle 문턱 0.35 · 무게 3
    body = yaml.safe_load(tune.render(["L1", "E_wz02", "P_a035w3"]))["controller_server"]["ros__parameters"]
    base, e, p = (body[f"FollowPathMPPI_{s}"] for s in ("L1", "E_wz02", "P_a035w3"))
    assert base["wz_std"] == 0.4 and e["wz_std"] == 0.2
    assert {k: v for k, v in e.items() if k != "wz_std"} == {k: v for k, v in base.items() if k != "wz_std"}
    assert (base["PathAngleCritic"]["max_angle_to_furthest"], base["PathAngleCritic"]["cost_weight"]) == (1.0, 2.0)
    assert (p["PathAngleCritic"]["max_angle_to_furthest"], p["PathAngleCritic"]["cost_weight"]) == (0.35, 3.0)
    rest = {k: v for k, v in p["PathAngleCritic"].items() if k not in ("max_angle_to_furthest", "cost_weight")}
    assert rest == {k: v for k, v in base["PathAngleCritic"].items()
                    if k not in ("max_angle_to_furthest", "cost_weight")}
    assert {k: v for k, v in p.items() if k != "PathAngleCritic"} == {
        k: v for k, v in base.items() if k != "PathAngleCritic"}


def test_0b6_candidates_change_only_the_shim_rotation_speed():
    """N04 · N06은 RotationShim 제자리 회전 속도만 낮춘다(docs/mppi_0b6_time_rule_2026-12-03.md 5절)."""
    body = yaml.safe_load(tune.render(["L1", "N04", "N06"]))["controller_server"]["ros__parameters"]
    base, n04, n06 = (body[f"FollowPathMPPI_{s}"] for s in ("L1", "N04", "N06"))
    assert base["rotate_to_heading_angular_vel"] == 1.0
    assert n04 == {**base, "rotate_to_heading_angular_vel": 0.4}
    assert n06 == {**base, "rotate_to_heading_angular_vel": 0.6}


def test_delay_comp_candidate_differs_from_l1_only_in_seven_keys():
    """G는 TimingShim 안에 DelayCompShim을 끼우고 지연 보상을 켠다(docs/mppi_delay_comp_design_2026-12-03.md 8절 15번)."""
    body = yaml.safe_load(tune.render(["L1", "G"]))["controller_server"]["ros__parameters"]
    base, g = body["FollowPathMPPI_L1"], body["FollowPathMPPI_G"]
    diff = {k for k in base.keys() | g.keys() if base.get(k, object()) != g.get(k, object())}
    assert diff == {"timed_controller", "inner_controller", "delay_comp_enabled", "delay_comp_delay_s",
                    "delay_comp_tau_s", "delay_comp_use_stamp_age", "summary_level"}
    # 시뮬 Nav2 로그 수준이 warn이라 요약 줄(칸 유효 조건의 근거)을 warn으로 남긴다
    assert g["summary_level"] == "warn" and base["summary_level"] == "info"
    assert g["primary_controller"] == tune.TIMING_SHIM
    assert g["timed_controller"] == "pode_delay_comp::DelayCompShim"
    assert g["inner_controller"] == tune.MPPI_PLUGIN and "inner_controller" not in base
    assert (g["delay_comp_enabled"], g["delay_comp_delay_s"], g["delay_comp_tau_s"],
            g["delay_comp_use_stamp_age"]) == (True, 0.055, 0.065, True)


def test_unknown_candidates_are_refused():
    with pytest.raises(ValueError, match="unknown candidate"):
        tune.render(["S_nope"])


# ---- shim 지표 ----
def straight_path(x0, x1, y=0.0, n=40):
    return [[x0 + (x1 - x0) * k / (n - 1), y] for k in range(n)]


def test_shim_angle_measures_the_path_point_0_15_m_ahead_in_the_body_frame():
    path = straight_path(0.0, 1.0)
    assert sm.shim_angle(path, (0.0, 0.0, 0.0)) == pytest.approx(0.0)
    assert sm.shim_angle(path, (0.0, 0.0, 0.5)) == pytest.approx(-0.5, abs=0.02)
    assert sm.shim_angle(path, (0.0, -0.04, 0.0)) == pytest.approx(math.atan2(0.04, 0.154), abs=0.02)


def test_commands_are_split_by_compute_stamps():
    cmd = [[1.000, 0.1, 0.2], [1.050, 0.0, 0.8], [1.100, 0.0, 0.0], [1.150, 0.05, 0.0]]
    assert sm.label_cmds(cmd, [0.995, 1.149]) == ["mppi", "rot", "zero", "mppi"]


def test_a_compute_stamp_well_after_a_command_does_not_claim_it():
    # 15 ms 앞은 짝, 4 ms 뒤(콜백 순서)도 짝, 10 ms 뒤는 짝이 아니다
    cmd = [[2.000, 0.0, 0.5], [2.100, 0.0, 0.5], [2.200, 0.0, 0.5]]
    assert sm.label_cmds(cmd, [1.985, 2.104, 2.210]) == ["mppi", "mppi", "rot"]


def leg_rec(cmd, compute, kept, truth, ctl="FollowPathMPPI_L1"):
    return {"controller": ctl, "cmd": cmd, "compute": [[t, ctl, 5.0] for t in compute],
            "kept": kept, "truth": truth}


def test_a_rotation_right_after_a_middle_path_counts_as_a_re_intervention():
    path = straight_path(0.3, 1.3)  # 경로는 로봇 자리에서 시작한다
    truth = [[t / 20, 0.3, 0.0, 0.0] for t in range(0, 101)]
    kept = [[0.0, path], [2.0, path]]
    # 0~2 s MPPI, 2.1~2.4 s shim 회전 7개, 그 뒤 MPPI. 첫 경로 뒤 회전 1개(0.1 s)
    cmd, compute = [], []
    for k in range(101):
        t = k / 20
        if 2.1 <= t <= 2.4 + 1e-9:
            cmd.append([t, 0.0, 0.5])
        elif abs(t - 0.1) < 1e-9:
            cmd.append([t, 0.0, 0.3])
        else:
            cmd.append([t, 0.1, 0.0])
            compute.append(t)
    out = sm.leg_shim(leg_rec(cmd, compute, kept, truth), (1.3, 0.0), 0.0, 5.0)
    assert out["mid_reint_n"] == 1 and out["mid_reint_cmd_s"] == pytest.approx(0.35)
    assert out["first_rot_s"] == pytest.approx(0.05) and out["mid_single_n"] == 0
    assert out["shim_gt025_frac"] == 0.0 and out["mppi_cmd_n"] > 0


def test_rpp_legs_without_compute_stamps_have_no_shim_values():
    out = sm.leg_shim(leg_rec([[0.0, 0.0, 0.5]], [], [], [[0.0, 0, 0, 0]], ctl="FollowPathGoal"),
                      (1.0, 0.0), 0.0, 1.0)
    assert set(out.values()) == {None}


def test_far_stalls_count_only_away_from_the_goal():
    still_far = [[t * 0.5, 0.0, 0.0, 0.0] for t in range(30)]  # 15 s, goal 0.08 m
    assert sm.stall_far(still_far, (0.08, 0.0), 10.0, 0.05) == (1, pytest.approx(14.5))
    assert sm.stall_far(still_far, (0.04, 0.0), 10.0, 0.05)[0] == 0


def test_leg_metrics_use_the_leg_goal_and_report_the_end_yaw_error():
    cfg = {**mv.load(SCENES / "e3_side.yaml"), "cmd_period_s": 0.05}
    leg = mv.legs_of(cfg)[1]
    g = leg["goal"]
    yaw = math.radians(g["yaw_deg"]) + 0.1
    rec = {"scenario": "e3_side", "leg": "side7", "controller": "FollowPathMPPI_L1", "repeat": 0,
           "status": "SUCCEEDED", "t_start": 0.0, "t_end": 5.0, "start_cfg": leg["start"],
           "goal": g, "start_pose": [leg["start"]["x"], leg["start"]["y"],
                                     math.radians(leg["start"]["yaw_deg"])],
           "truth": [[t, g["x"] - 0.01, g["y"], yaw] for t in (0.0, 5.0)],
           "cmd": [[0.0, 0.0, 0.0]], "scan_min": [], "movers": [], "plans": [], "kept": [],
           "compute": [], "movers_names": []}
    row = mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())
    assert row["ok"] and row["leg"] == "side7"
    assert row["end_err_m"] == pytest.approx(0.01) and row["end_yaw_err_rad"] == pytest.approx(0.1)
    assert row["start_err_m"] == pytest.approx(0.0)


# ---- 칸 표 ----
def test_tune_report_counts_far_stalls_per_repeat_for_b():
    import tune_report as tr

    def row(rep, stall_s, leg="side5"):
        return {"scenario": "e3_side", "leg": leg, "controller": "FollowPathMPPI_S_once",
                "repeat": rep, "stall_far_s": stall_s, "mid_reint_cmd_s": None,
                "mppi_cmd_n": None, "shim_gt025_n": None}
    rows = [row(0, 0.0), row(0, 12.0, "side7"), row(1, 9.0), row(2, 0.0), row(3, 0.0), row(4, 0.0)]
    assert "1/5판" in tr.verdicts(rows) and "→ 재현\n" in tr.verdicts(rows) + "\n"
    assert "재현 안 됨" in tr.verdicts([row(r, 9.9) for r in range(5)])
    assert "→ 재현" in tr.verdicts(rows[:4])  # 3판이어도 멈춘 판이 있으면 재현
    assert "판정 보류(판 2 < 5)" in tr.verdicts([row(0, 0.0), row(1, 0.0)])
    other = [{**r, "controller": "FollowPathMPPI_L1"} for r in rows]
    assert "멈춤 있음(참고)" in tr.verdicts(other) and "재현" not in tr.verdicts(other)


def test_tune_report_pools_the_shim_fraction_for_a():
    import tune_report as tr
    rows = [{"scenario": "oe3", "leg": "to_e3", "controller": "FollowPathMPPI_L1", "repeat": 0,
             "mid_reint_cmd_s": 0.5, "mppi_cmd_n": 100, "shim_gt025_n": 30, "stall_far_s": 0},
            {"scenario": "oe3", "leg": "to_oout", "controller": "FollowPathMPPI_L1", "repeat": 0,
             "mid_reint_cmd_s": 0.5, "mppi_cmd_n": 300, "shim_gt025_n": 60, "stall_far_s": 0}]
    text = tr.verdicts(rows)
    assert "22 %" in text and "재현 안 됨" in text  # 90/400, 0.5 s < 1.7 s
    rows[0]["mid_reint_cmd_s"] = 3.0
    assert "→ 재현" in tr.verdicts(rows)  # 평균 1.75 s
    # e3_box 자료는 A에 섞지 않는다
    box = [{**r, "scenario": "e3_box", "mid_reint_cmd_s": 0.0, "shim_gt025_n": 0} for r in rows]
    assert tr.verdicts(rows + box) == tr.verdicts(rows)


def test_tune_report_table_shows_path_deviation_mean_and_max():
    import tune_report as tr

    def row(mean_m, max_m):
        return {"scenario": "oe3", "leg": "to_oout", "controller": "FollowPathMPPI_L1", "repeat": 0,
                "ok": True, "time_s": 10.0, "turn_s": 3.0, "end_err_m": 0.03, "end_yaw_err_rad": 0.05,
                "stall_far": 0, "stall_far_s": 0.0, "mid_reint_cmd_s": 1.0, "mid_reint_n": 2,
                "mppi_cmd_n": 100, "shim_gt025_n": 30, "body_min_m": 0.05, "start_ok": True,
                "path_err_mean_m": mean_m, "path_err_max_m": max_m}
    head, _, line = tr.leg_table([row(0.01, 0.04), row(0.03, 0.09), row(None, None)]).split("\n")
    assert head.count("|") == line.count("|")
    cells = [c.strip() for c in line.split("|")]
    assert cells[[h.strip() for h in head.split("|")].index("경로 이탈 m (평균, 최대)")] == "0.020, 0.090"


# ---- 후보 고르기 ----
def _leg(ctl, leg, rep, scen="oe3", **kw):
    row = {"scenario": scen, "leg": leg, "controller": ctl, "repeat": rep, "ok": True, "time_s": 10.0,
           "turn_s": 3.0, "stop_s": 0.5, "drive_s": 6.0, "drive_vx": 0.1, "path_m": 0.6, "body_min_m": 0.05,
           "end_err_m": 0.03, "end_yaw_err_rad": 0.05, "mid_reint_cmd_s": 1.0, "stall_far_s": 0.0,
           "blocked": 0, "path_err_mean_m": 0.01, "path_err_max_m": 0.04,
           "plan_in_band": False, "truth_in_band": False, "in_corridor": False}
    row.update(kw)
    return row


def _s_rows(cand_kw=None, legs=("to_e3", "to_oout"), reps=10):
    import tune_pick as tp
    rows = []
    for rep in range(10):
        for i, leg in enumerate(("to_e3", "to_oout")):
            rows.append(_leg(tp.RPP, leg, rep, time_s=10.0 + 0.1 * (rep % 2)))
            rows.append(_leg(tp.L1, leg, rep, mid_reint_cmd_s=4.0))
    for rep in range(reps):
        for leg in legs:
            rows.append(_leg("FollowPathMPPI_S_050", leg, rep,
                             **{"time_s": 10.0 + 0.1 * (rep % 2), **(cand_kw or {})}))
    return rows


def test_pick_s_passes_a_complete_candidate_and_rejects_a_missing_direction():
    import tune_pick as tp
    assert tp.s_table(_s_rows())["FollowPathMPPI_S_050"]["pass"]
    assert not tp.s_table(_s_rows(legs=("to_e3",)))["FollowPathMPPI_S_050"]["pass"]
    assert not tp.s_table(_s_rows(reps=9))["FollowPathMPPI_S_050"]["pass"]
    assert not tp.s_table(_s_rows({"mid_reint_cmd_s": 2.1}))["FollowPathMPPI_S_050"]["pass"]
    assert not tp.s_table(_s_rows({"turn_s": 3.6}))["FollowPathMPPI_S_050"]["pass"]
    assert not tp.s_table(_s_rows({"time_s": 11.0}))["FollowPathMPPI_S_050"]["pass"]


def test_pick_s_counts_contacts_per_repeat():
    import tune_pick as tp
    rows = _s_rows()
    # L1: 한 판의 두 구간에서 접촉(1판). 후보: 서로 다른 두 판에서 한 번씩(2판) → 늘었다
    for r in rows:
        if r["controller"] == tp.L1 and r["repeat"] == 0:
            r["body_min_m"] = 0.0
        if r["controller"] == "FollowPathMPPI_S_050" and (r["repeat"], r["leg"]) in ((1, "to_e3"), (2, "to_oout")):
            r["body_min_m"] = 0.004
    res = tp.s_table(rows)
    assert res[tp.L1]["contact_reps"] == 1 and res["FollowPathMPPI_S_050"]["contact_reps"] == 2
    assert not res["FollowPathMPPI_S_050"]["pass"]


def _g_rows(ctl, reps=10, legs=("side5", "side7", "side9"), **kw):
    return [_leg(ctl, leg, rep, scen="e3_side", **kw) for rep in range(reps) for leg in legs]


def test_pick_g_needs_all_three_starts_ten_times_in_both_modes_and_every_yaw():
    import tune_pick as tp
    base, once = "FollowPathMPPI_G_noangle", "FollowPathMPPI_G_noangle_S_once"
    assert tp.g_table(_g_rows(base) + _g_rows(once))["pairs"][base]["pass"]
    assert not tp.g_table(_g_rows(base) + _g_rows(once, legs=("side5", "side7")))["pairs"][base]["pass"]
    assert not tp.g_table(_g_rows(base) + _g_rows(once, reps=9))["pairs"][base]["pass"]
    assert base not in tp.g_table(_g_rows(base))["pairs"]  # once 짝이 없으면 판정 대상이 아니다
    for bad in ({"end_yaw_err_rad": None}, {"end_yaw_err_rad": -0.13}, {"end_err_m": 0.051},
                {"stall_far_s": 10.5}, {"blocked": 1}, {"ok": False}):
        rows = _g_rows(base) + _g_rows(once)
        rows[-1].update(bad)
        assert not tp.g_table(rows)["pairs"][base]["pass"], bad
    # L1의 once 짝은 S_once
    assert tp.g_table(_g_rows(tp.L1) + _g_rows("FollowPathMPPI_S_once"))["pairs"][tp.L1]["pass"]


def test_pick_g_prefers_the_smaller_end_yaw_error_then_time():
    import tune_pick as tp
    rows = (_g_rows("FollowPathMPPI_G_noangle", end_yaw_err_rad=0.10) + _g_rows("FollowPathMPPI_G_noangle_S_once")
            + _g_rows("FollowPathMPPI_G_angle1", end_yaw_err_rad=0.02) + _g_rows("FollowPathMPPI_G_angle1_S_once"))
    assert tp.g_table(rows)["pick"] == "FollowPathMPPI_G_angle1"


def test_pick_same_uses_the_scene_rule_for_time_runs():
    import tune_pick as tp
    # oe3는 통로 장면이 아니라 전체 판, c_moving은 옛 기준(계획 · 실제 모두 띠 안), f_cart는 실제 궤적 기준
    assert tp.time_runs("oe3")(_leg("x", "to_e3", 0))
    in_plan_only = _leg("x", "", 0, scen="c_moving", plan_in_band=True, truth_in_band=False, in_corridor=False)
    truth_only = _leg("x", "", 0, scen="f_cart", plan_in_band=False, truth_in_band=True, in_corridor=False)
    assert not tp.time_runs("c_moving")(in_plan_only)
    assert tp.time_runs("c_moving")(_leg("x", "", 0, scen="c_moving", in_corridor=True))
    assert tp.time_runs("f_cart")(truth_only) and not tp.time_runs("c_moving")(truth_only)
    assert not tp.time_runs("oe3")(_leg("x", "to_e3", 0, ok=False))


def test_pick_same_flags_short_cells_and_success_and_contact():
    import tune_pick as tp
    base = [_leg(tp.L1, "to_e3", r, time_s=10 + 0.1 * (r % 2)) for r in range(10)]
    cand = [_leg("C", "to_e3", r, time_s=12 + 0.1 * (r % 2)) for r in range(10)]
    [res] = tp.same_table(base + cand, tp.L1, ["C"])
    # L1 대비 시간 규칙은 남는다. 뺀 것은 RPP 대비 시간뿐이다(기준 10절)
    assert res["same"] is False and not res["time_ok"] and res["complete"]
    rpp = [{**r, "controller": tp.RPP} for r in base]
    assert tp.same_table(rpp + cand, tp.RPP, ["C"])[0]["same"] is True
    for r in cand:
        r["time_s"] -= 2.0
    assert tp.same_table(base + cand, tp.L1, ["C"])[0]["same"] is True
    cand[0]["ok"] = cand[1]["ok"] = False
    assert not tp.same_table(base + cand, tp.L1, ["C"])[0]["same"]
    cand[1]["ok"] = True
    cand[2]["body_min_m"] = 0.005
    assert not tp.same_table(base + cand, tp.L1, ["C"])[0]["same"]
    cand[2]["body_min_m"] = 0.05
    assert tp.same_table(base + cand, tp.L1, ["C"])[0]["same"]
    assert not tp.same_table(base + cand[:9], tp.L1, ["C"])[0]["complete"]
    assert not tp.same_table(base + cand[:9], tp.L1, ["C"])[0]["same"]
    # 기준 줄이 없는 구간은 빠뜨리지 않고 판정 불가로 낸다
    assert tp.same_table(cand, tp.L1, ["C"])[0]["same"] is None
    # 후보 줄이 없는 구간도 줄을 낸다
    [gone] = tp.same_table(base, tp.L1, ["C"])
    assert gone["n"] == 0 and gone["same"] is None
    # 시간 비교에 쓸 판이 없으면(통로 판 없음) L1 대비는 판정 불가
    cm = [{**r, "scenario": "c_moving", "leg": ""} for r in base + cand]
    assert tp.same_table(cm, tp.L1, ["C"])[0]["same"] is None


def test_pick_same_reports_the_old_band_basis_for_f_cart():
    import tune_pick as tp
    rows = []
    for ctl, t in ((tp.L1, 20.0), ("C", 20.5)):
        for r in range(10):
            rows.append(_leg(ctl, "", r, scen="f_cart", time_s=t + 0.1 * (r % 2), truth_in_band=True,
                             plan_in_band=r < 6, in_corridor=r < 6))
    [res] = tp.same_table(rows, tp.L1, ["C"])
    assert res["time_n"] == (10, 10) and res["old_n"] == (6, 6)
    assert res["old_diff"] == pytest.approx(0.5, abs=0.05)


def test_pick_rejects_duplicate_legs_and_split_repeats():
    import tune_pick as tp
    rows = _s_rows()
    with pytest.raises(ValueError, match="중복"):
        tp.check_unique(rows + rows[:1])
    # to_e3는 0~9, to_oout은 10~19: 두 방향을 다 가진 판이 없다
    split = [r for r in _s_rows() if r["controller"] != "FollowPathMPPI_S_050"]
    split += [_leg("FollowPathMPPI_S_050", "to_e3", r) for r in range(10)]
    split += [_leg("FollowPathMPPI_S_050", "to_oout", r) for r in range(10, 20)]
    assert not tp.s_table(split)["FollowPathMPPI_S_050"]["pass"]


def test_pick_s_can_judge_a_named_final_candidate_without_the_rpp_time_rule():
    import tune_pick as tp
    rows = [{**r, "controller": "FollowPathMPPI_final"} if r["controller"] == "FollowPathMPPI_S_050" else r
            for r in _s_rows({"time_s": 12.0})]
    assert "FollowPathMPPI_final" not in tp.s_table(rows)
    res = tp.s_table(rows, cands=["FollowPathMPPI_final"])
    assert not res["FollowPathMPPI_final"]["pass"] and not res["FollowPathMPPI_final"]["checks"]["time"]
    res = tp.s_table(rows, cands=["FollowPathMPPI_final"], rpp_time=False)
    assert res["FollowPathMPPI_final"]["pass"]
    # 뺀 것은 시간뿐이다: 멈춤이 있으면 그대로 탈락
    rows[-1]["blocked"] = 1
    assert not tp.s_table(rows, cands=["FollowPathMPPI_final"], rpp_time=False)["FollowPathMPPI_final"]["pass"]


def test_pick_loops_compares_missed_control_loops_on_fast_legs_only():
    import tune_pick as tp
    rows = [_leg(tp.RPP, "", r, scen="c_moving", rtf=1.0, missed_loops=1) for r in range(10)]
    rows += [_leg("FollowPathMPPI_S_open", "", r, scen="c_moving", rtf=1.0, missed_loops=1) for r in range(8)]
    # 느린 판(rtf < 0.9)의 놓침은 세지 않는다
    rows += [_leg("FollowPathMPPI_S_open", "", r, scen="c_moving", rtf=0.8, missed_loops=50) for r in (8, 9)]
    res = tp.loops_table(rows, ["FollowPathMPPI_S_open"])[0]
    assert (res["n"], res["missed"], res["slow"]) == (8, 8, 2)
    assert (res["base_n"], res["base_missed"]) == (10, 10) and res["ok"] is True
    rows[10]["missed_loops"] = 4  # 구간당 11/8 > 10/10
    assert tp.loops_table(rows, ["FollowPathMPPI_S_open"])[0]["ok"] is False
    # 놓침 수를 모르는 줄이 있으면 판정하지 않는다
    rows[0]["missed_loops"] = None
    assert tp.loops_table(rows, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    # 기준(RPP) 줄이 없는 장면도 판정하지 않는다
    assert tp.loops_table(rows[10:], ["FollowPathMPPI_S_open"])[0]["ok"] is None


def test_pick_load_reads_rtf_and_missed_loops(tmp_path):
    import csv

    import tune_pick as tp
    rows = [_leg(tp.RPP, "to_e3", 0, rtf=0.95, missed_loops=3), _leg(tp.RPP, "to_e3", 1, rtf="", missed_loops="")]
    with open(tmp_path / "a.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    got = tp.load([tmp_path / "a.csv"])
    assert (got[0]["rtf"], got[0]["missed_loops"]) == (pytest.approx(0.95), 3)
    assert (got[1]["rtf"], got[1]["missed_loops"]) == (None, None)


def test_tune_report_counts_missed_loops_from_each_cells_own_logs(tmp_path):
    import tune_report as tr
    warn = "[controller_server-9] [WARN] [{}] [pode1.controller_server]: Control loop missed its desired rate\n"
    for cell, stamps in (("A", (105.5, 300.0)), ("B", (106.0,))):
        (tmp_path / cell / "legs").mkdir(parents=True)
        (tmp_path / cell / "oe3").mkdir()
        (tmp_path / cell / "oe3" / "launch_1.out").write_text("".join(warn.format(t) for t in stamps), encoding="utf-8")
    # 같이 돈 옆 칸(B)의 경고는 A 구간에 섞이지 않는다
    assert tr.cell_missed(tmp_path / "A" / "legs") == [105.5, 300.0]
    assert tr.cell_missed(tmp_path / "B" / "legs") == [106.0]
    # 로그가 없는 칸은 0으로 세지 않고 멈춘다
    (tmp_path / "C" / "legs").mkdir(parents=True)
    with pytest.raises(FileNotFoundError):
        tr.cell_missed(tmp_path / "C" / "legs")


def test_pick_loops_needs_known_rtf_and_ten_complete_runs():
    import tune_pick as tp
    rows = [_leg(c, leg, r, rtf=1.0, missed_loops=0) for c in (tp.RPP, "FollowPathMPPI_S_open")
            for leg in ("to_e3", "to_oout") for r in range(10)]
    assert tp.loops_table(rows, ["FollowPathMPPI_S_open"])[0]["ok"] is True
    # 실시간 비를 모르는 구간이 있으면 판정하지 않는다
    unknown = [{**r, "rtf": None} if i == 25 else r for i, r in enumerate(rows)]
    assert tp.loops_table(unknown, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    # 한 방향이 빠졌거나 10판이 안 되면 판정하지 않는다
    short = [r for r in rows if not (r["controller"] != tp.RPP and r["leg"] == "to_oout")]
    assert tp.loops_table(short, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    few = [r for r in rows if not (r["controller"] != tp.RPP and r["repeat"] >= 5)]
    assert tp.loops_table(few, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    # 두 쪽 모두 한 방향이 통째로 빠져도 oe3는 두 방향이 있어야 한다
    one_way = [r for r in rows if r["leg"] == "to_e3"]
    assert tp.loops_table(one_way, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    box = [{**r, "scenario": "e3_box"} for r in one_way]  # e3_box도 oe3처럼 두 방향이다
    assert tp.loops_table(box, ["FollowPathMPPI_S_open"])[0]["ok"] is None
    # 느린 구간이라도 놓침 수를 모르면 판정하지 않는다
    slow = [{**r, "rtf": 0.5, "missed_loops": None} if i == 25 else r for i, r in enumerate(rows)]
    assert tp.loops_table(slow, ["FollowPathMPPI_S_open"])[0]["ok"] is None


def test_sensitivity_variants_differ_from_g_in_one_key():
    """민감도 변형은 G와 d 또는 τ 하나만 다르다(docs/mppi_0b6_time_rule_2026-12-03.md 5.4절)."""
    specs = ["L1", "G", "G+d044", "G+d066", "G+t052", "G+t078"]
    body = yaml.safe_load(tune.render(specs))["controller_server"]["ros__parameters"]
    g = body["FollowPathMPPI_G"]
    want = {"FollowPathMPPI_G_d044": ("delay_comp_delay_s", 0.044), "FollowPathMPPI_G_d066": ("delay_comp_delay_s", 0.066),
            "FollowPathMPPI_G_t052": ("delay_comp_tau_s", 0.052), "FollowPathMPPI_G_t078": ("delay_comp_tau_s", 0.078)}
    for name, (key, value) in want.items():
        v = body[name]
        assert {k for k in g.keys() | v.keys() if g.get(k, object()) != v.get(k, object())} == {key}, name
        assert v[key] == value
    assert set(want) <= set(body["controller_plugins"])


def test_the_committed_sensitivity_file_is_what_the_tool_renders():
    path = tune.ROOT / "sim" / "fleet_gz_sim" / "nav_overrides" / "mppi_0b6_sens.yaml"
    assert path.read_text(encoding="utf-8") == tune.render(["L1", "G", "G+d044", "G+d066", "G+t052", "G+t078"])


def test_the_committed_once_file_is_what_the_tool_renders():
    path = tune.ROOT / "sim" / "fleet_gz_sim" / "nav_overrides" / "mppi_0b6_once.yaml"
    assert path.read_text(encoding="utf-8") == tune.render(["L1", "S_once", "G", "G+S_once"])


def test_g_once_differs_from_g_only_in_the_once_flag():
    body = yaml.safe_load(tune.render(["L1", "S_once", "G", "G+S_once"]))["controller_server"]["ros__parameters"]
    g, once = body["FollowPathMPPI_G"], body["FollowPathMPPI_G_S_once"]
    assert {k for k in g.keys() | once.keys() if g.get(k, object()) != once.get(k, object())} == {"rotate_to_heading_once"}
    assert once["rotate_to_heading_once"] is True


def test_g_settle_differs_from_g_only_in_the_settle_flag():
    """G_settle은 G에 정착만 켠 것이다(docs/mppi_settle_criteria_2026-12-04.md 2절)."""
    body = yaml.safe_load(tune.render(["G", "G+settle"]))["controller_server"]["ros__parameters"]
    g, st = body["FollowPathMPPI_G"], body["FollowPathMPPI_G_settle"]
    assert {k for k in g.keys() | st.keys() if g.get(k, object()) != st.get(k, object())} == {"delay_comp_settle_enabled"}
    assert st["delay_comp_settle_enabled"] is True
    assert body["controller_plugins"][-2:] == ["FollowPathMPPI_G", "FollowPathMPPI_G_settle"]


def test_the_committed_settle_file_is_what_the_tool_renders():
    path = tune.ROOT / "sim" / "fleet_gz_sim" / "nav_overrides" / "mppi_settle.yaml"
    assert path.read_text(encoding="utf-8") == tune.render(["G", "G+settle"])


def test_the_settle_file_g_block_is_the_0b6_g_block():
    """이 칸의 G는 0b-7 G와 같은 블록이다."""
    nav = tune.ROOT / "sim" / "fleet_gz_sim" / "nav_overrides"
    old = yaml.safe_load((nav / "mppi_0b6.yaml").read_text(encoding="utf-8"))
    new = yaml.safe_load((nav / "mppi_settle.yaml").read_text(encoding="utf-8"))
    key = "FollowPathMPPI_G"
    assert new["controller_server"]["ros__parameters"][key] == old["controller_server"]["ros__parameters"][key]


# ---- 12-09 MPPI v2 ----
def _flat(block):
    out = {}
    for k, v in block.items():
        if isinstance(v, dict):
            out.update({f"{k}.{n}": x for n, x in v.items()})
        else:
            out[k] = v
    return out


@pytest.mark.parametrize("spec, changed", [
    ("G+settle+A1", {"max_angular_accel": 3.2}),
    ("G+settle+A2_40", {"time_steps": 40}),
    ("G+settle+A2_30", {"time_steps": 30}),
    ("G+settle+A2p", {"PathAlignCritic.threshold_to_consider": 0.10,
                      "PathAngleCritic.threshold_to_consider": 0.10}),
    ("G+settle+A1+A2_40", {"max_angular_accel": 3.2, "time_steps": 40}),
    ("G+settle+A3", {"delay_comp_arrive_enabled": True}),
    ("G+settle+V1b", {"angular_dist_threshold": 0.5, "max_angular_accel": 3.2}),
])
def test_v2_candidates_change_only_their_values_over_g_settle(spec, changed):
    body = yaml.safe_load(tune.render(["G+settle", spec]))["controller_server"]["ros__parameters"]
    base = _flat(body["FollowPathMPPI_G_settle"])
    cand = _flat(body[tune.controller_name(spec)])
    assert base["max_angular_accel"] == 2.0 and base["time_steps"] == 56
    assert base["PathAlignCritic.threshold_to_consider"] == 0.25
    assert base["PathAngleCritic.threshold_to_consider"] == 0.25
    assert base["PathFollowCritic.threshold_to_consider"] == 0.5
    assert base["delay_comp_settle_enabled"] is True
    assert base["angular_dist_threshold"] == 0.25 and base["rotate_to_heading_angular_vel"] == 1.0
    diff = {k: v for k, v in cand.items() if base.get(k) != v}
    # 바탕에 없던 키는 후보 값 키뿐이다(A3)
    assert diff == changed and set(cand) == set(base) | set(changed)


def test_a3d_differs_from_a3_only_in_the_shim_disengage_threshold():
    text = tune.render(["G+settle+A3", "G+settle+A3+d"])
    body = yaml.safe_load(text)["controller_server"]["ros__parameters"]
    a3, a3d = body["FollowPathMPPI_G_settle_A3"], body["FollowPathMPPI_G_settle_A3_d"]
    assert {k for k in set(a3) | set(a3d) if a3.get(k) != a3d.get(k)} == {"angular_disengage_threshold"}
    assert a3d["angular_disengage_threshold"] == 0.15 < a3d["angular_dist_threshold"] == 0.25


def test_a3e_and_a3f_change_only_the_shim_values_they_name():
    text = tune.render(["G+settle+A3", "G+settle+A3+e", "G+settle+A3+e+f"])
    body = yaml.safe_load(text)["controller_server"]["ros__parameters"]
    a3, a3e, a3f = (body["FollowPathMPPI_G_settle_A3" + s] for s in ("", "_e", "_e_f"))
    assert {k for k in set(a3) | set(a3e) if a3.get(k) != a3e.get(k)} == {"angular_disengage_threshold"}
    assert a3e["angular_disengage_threshold"] == 0.20 < a3e["angular_dist_threshold"] == 0.25
    assert {k for k in set(a3e) | set(a3f) if a3e.get(k) != a3f.get(k)} == {"max_angular_accel"}
    assert a3f["max_angular_accel"] == 3.2 and a3f["angular_dist_threshold"] == 0.25


# ---- 12-11 A3h(docs/mppi_a3h_criteria_2026-12-11.md) ----
A3G, A3H1, A3H2 = "G+settle+A3+e+f+g", "G+settle+A3+e+f+g+h1", "G+settle+A3+e+f+g+h2"


def _blocks(*specs):
    data = yaml.safe_load(tune.render(list(specs)))
    return data, data["controller_server"]["ros__parameters"]


def _diff(a, b):
    a, b = _flat(a), _flat(b)
    return {k: (a.get(k), b.get(k)) for k in set(a) | set(b) if a.get(k) != b.get(k)}


def test_a3g_differs_from_a3f_only_in_the_shim_engage_threshold():
    _, body = _blocks("G+settle+A3+e+f", A3G)
    assert _diff(body["FollowPathMPPI_G_settle_A3_e_f"], body["FollowPathMPPI_G_settle_A3_e_f_g"]) == {
        "angular_dist_threshold": (0.25, 0.5)}


def test_a3h1_differs_from_a3g_only_in_the_cost_critic_weight():
    _, body = _blocks(A3G, A3H1)
    assert _diff(body["FollowPathMPPI_G_settle_A3_e_f_g"], body["FollowPathMPPI_G_settle_A3_e_f_g_h1"]) == {
        "CostCritic.cost_weight": (1.0, 0.5)}


def test_a3h2_keeps_the_a3g_controller_and_changes_only_the_local_inflation():
    _, g = _blocks(A3G)
    data, h2 = _blocks(A3H2)
    assert _diff(g["FollowPathMPPI_G_settle_A3_e_f_g"], h2["FollowPathMPPI_G_settle_A3_e_f_g_h2"]) == {}
    assert set(data) == {"controller_server", "local_costmap"}
    assert data["local_costmap"] == {"local_costmap": {"ros__parameters": {
        "inflation_layer": {"cost_scaling_factor": 100.0, "inflation_radius": 0.0875}}}}
    # 다른 층은 덮지 않는다(바꾸는 키는 팽창 기울기 · 반지름 둘, 기준 3절)
    base = yaml.safe_load(tune.NAV2.read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]
    assert base["inflation_layer"]["cost_scaling_factor"] == 3.0 and base["inflation_layer"]["inflation_radius"] == 0.15


def test_a_costmap_candidate_must_be_alone_in_its_file():
    for specs in ([A3G, A3H2], ["L1", "h2"], ["G+h2+h2"]):
        with pytest.raises(ValueError, match="alone"):
            tune.render(specs)
    assert "local_costmap" not in yaml.safe_load(tune.render([A3G, A3H1]))
    # 같은 costmap 후보끼리는 한 파일에 둘 수 있다(모두 같은 costmap을 본다)
    assert "local_costmap" in yaml.safe_load(tune.render([A3H2, A3H1 + "+h2"]))


@pytest.mark.parametrize("name, specs", [("mppi_a3h.yaml", [A3G, A3H1]), ("mppi_a3h2.yaml", [A3H2])])
def test_the_committed_a3h_files_are_what_the_tool_renders(name, specs):
    path = tune.ROOT / "sim" / "fleet_gz_sim" / "nav_overrides" / name
    assert path.read_text(encoding="utf-8") == tune.render(specs)
