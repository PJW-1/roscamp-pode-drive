"""A3h 판 준비 도구 시험(ROS · Gazebo 없이). python3 -m pytest -q results/2026-12-11/mppi_a3h/scripts"""
import csv
import math
import shlex
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "tools" / "nav_bench"))

import a3h_judge as aj  # noqa: E402
import check_setup as chk  # noqa: E402
import clearance_speed as cs  # noqa: E402
import costcritic_along as cc  # noqa: E402
import gap_cost_table as gt  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

SCENES = HERE.parent / "scenes"


# ---- A3h2 값 계산표(기준 3절) ----
def test_the_local_footprint_has_the_radii_the_table_uses():
    pts, radius = gt.local_footprint()
    ins, circ = gt.footprint_radii(pts)
    assert ins == pytest.approx(0.040) and circ == pytest.approx(0.0845, abs=5e-4) and radius == 0.15


def test_the_a3h2_design_follows_the_3cm_rule():
    """기울기 = ceil(ln 20 / 0.03) = 100, 반지름 = ceil(외접 / 칸) · 칸 = 7칸 = 0.0875(외접 거리 비용 2 ≥ 1)."""
    ins, circ = gt.footprint_radii(gt.local_footprint()[0])
    assert gt.design(circ) == (0.0875, 100.0)
    assert gt.cell_radius(0.0875) == 7 and gt.cell_radius(0.07) == 6 and gt.cell_radius(0.15) == 12
    assert math.exp(-100.0 * 0.03) < gt.DROP < math.exp(-99.0 * 0.03)
    assert gt.possible_collision_cost(100.0, ins, circ, 0.0875) == 2
    assert gt.candidates(circ)[-1][1:] == (100.0, 0.0875)
    assert chk.LOCAL_INFLATION == ((3.0, 0.15), gt.design(circ)[::-1])  # 판 전 확인의 기대값 (k, r) = 계산식


@pytest.mark.parametrize("k, r, c7, c8", [(3.0, 0.15, 218, 210), (15.0, 0.15, 123, 102), (100.0, 0.07, 0, 0),
                                         (100.0, 0.0875, 2, 0)])
def test_gap_center_costs(k, r, c7, c8):
    assert gt.center_cells() == [7, 8]
    assert (gt.cost(7, k, 0.040, r), gt.cost(8, k, 0.040, r)) == (c7, c8)


@pytest.mark.parametrize("x_cm, a3g, old, first, new", [
    (0.0, 253, 253, 253, 253), (1.25, 242, 208, 72, 72), (2.5, 233, 173, 20, 20), (3.0, 230, 160, 12, 12),
    (3.5, 226, 149, 7, 7), (3.75, 225, 143, 0, 5), (4.0, 223, 138, 0, 4), (4.45, 220, 129, 0, 2), (4.75, 218, 123, 0, 2),
    (5.0, 216, 119, 0, 0)])
def test_costs_by_distance_from_the_body_edge(x_cm, a3g, old, first, new):
    """기준 3절 표 A의 줄들(몸 경계에서 거리, 그 거리에 칸 중심이 있을 때). 새 값은 외접(+4.45 cm)에서 2, 7칸(+4.75 cm) 밖 0."""
    n = (0.040 + x_cm / 100) / gt.RES
    assert [gt.cost(n, k, 0.040, r) for _, k, r in gt.candidates(0.0845)] == [a3g, old, first, new]


def test_grid_cells_near_the_edge():
    """표 B: 실제 칸 중심 거리. 축 위 칸(4 · 5 · 6칸, 5칸은 (4, 3)과 같은 거리)은 경계 밖 1.0 · 2.25 · 3.5 cm(inscribed 0.040이 칸의 배수가 아님)."""
    offs = {ij: (round(x, 5), gt.cost(n, 100.0, 0.040, 0.0875)) for x, n, ij in gt.grid_offsets(0.040)}
    assert offs[(4, 0)] == (0.01, 92) and offs[(4, 3)] == (0.0225, 26) and offs[(6, 0)] == (0.035, 7)
    assert offs[(6, 1)][1] == 6 and offs[(3, 2)] == (0.00507, 151) and offs[(7, 0)] == (0.0475, 2)
    assert offs[(5, 5)][1] == 0  # 칸 거리 7.07 > 7칸
    assert gt.cost(math.hypot(6, 1), 100.0, 0.040, 0.07) == 0  # 19시 첫 설계는 6칸에서 끊김


def test_possible_collision_cost():
    """반지름 < 회전 반지름(0.07)이면 0, 그 밖은 회전 반지름의 비용(0.0875 → 2)."""
    assert gt.possible_collision_cost(3.0, 0.040, 0.0845, 0.15) == 220
    assert gt.possible_collision_cost(15.0, 0.040, 0.0845, 0.15) == 129
    assert gt.possible_collision_cost(100.0, 0.040, 0.0845, 0.07) == 0
    assert gt.possible_collision_cost(100.0, 0.040, 0.0845, 0.0875) == 2


@pytest.mark.parametrize("k, r", [(3.0, 0.15), (15.0, 0.15), (100.0, 0.07), (100.0, 0.0875)])
def test_the_inflation_does_not_change_what_pode_fsm_and_rpp_call_blocked(k, r):
    """inscribed 안(253 → 99)과 장애물 칸(254 → 100)은 팽창 값과 상관없다(반지름 ≥ inscribed). 팽창 칸은 252 이하라 98 이하."""
    assert [gt.cost(n, k, 0.040, r) for n in (0, 1, 2, 3)] == [254, 253, 253, 253]
    assert max(gt.cost(n, k, 0.040, r) for n in range(4, 13)) <= 252
    assert (gt.occ(252), gt.occ(253), gt.occ(254), gt.occ(1), gt.occ(0)) == (98, 99, 100, 1, 0)
    assert gt.cost(13, 3.0, 0.040, 0.15) == 0 and gt.cost(12, 3.0, 0.040, 0.15) == 181


# ---- 실물 거리별 속도(기준 2절) ----
def _write(path, head, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)


def test_bins_and_means():
    m = cs.bin_means([(0.05, 0.1), (0.12, 0.08), (0.14, 0.10), (None, 1.0), (0.5, 0.12)])
    assert m == {0: (0.1, 1), 1: (pytest.approx(0.09), 2), 4: (0.12, 1)}


def test_real_samples_use_leg_windows_drop_and_end_skip(tmp_path):
    _write(tmp_path / "cmd_vel.csv", ["t", "vx", "wz"], [[1.0, 0.10, 0], [2.0, 0.005, 0], [3.0, 0.06, 0], [9.0, 0.1, 0]])
    _write(tmp_path / "odom.csv", ["t", "x", "y", "yaw", "vx", "wz"],
           [[0.5, 0, 0, 0, 0, 0], [1.0, 0.0, 0, 0, 0.1, 0], [3.0, 0.9, 0, 0, 0.06, 0], [4.0, 1.0, 0, 0, 0, 0]])
    _write(tmp_path / "scan_min.csv", ["t", "front", "left", "right", "all"],
           [[0.9, 0.5, 0.12, 0.30, 0.12], [2.9, 0.5, "", 0.18, 0.18]])
    _write(tmp_path / "s.csv", ["idx", "kind", "controller", "t0", "t1"],
           [[1, "cart", "A", 0.8, 4.0], [2, "trip", "B", 8.0, 10.0]])
    g = cs.real_samples(tmp_path, tmp_path / "s.csv")
    assert g[("A", "cart")]["all_cmd"] == [(0.12, 0.10), (0.18, 0.06)]
    assert g[("A", "cart")]["side_cmd"] == [(0.12, 0.10), (0.18, 0.06)]
    assert ("B", "trip") in g
    assert ("B", "trip") not in cs.real_samples(tmp_path, tmp_path / "s.csv", drop={2})
    # 끝 자리(x 1.0)에서 0.3 m 안인 t 3.0(x 0.9) 표본은 빠진다
    near = cs.real_samples(tmp_path, tmp_path / "s.csv", end_skip_m=0.3)
    assert near[("A", "cart")]["all_cmd"] == [(0.12, 0.10)]


# ---- 판정(기준 4절) ----
def _rec(cmd, scan, truth, goal=(1.0, 0.0)):
    return {"t_start": 0.0, "t_end": 10.0, "goal": {"x": goal[0], "y": goal[1], "yaw_deg": 0},
            "cmd": cmd, "scan_min": scan, "truth": truth}


def test_speed_samples_skip_stops_outside_the_window_and_the_goal_approach():
    rec = _rec(cmd=[[1.0, 0.1, 0.0], [2.0, 0.0, 0.5], [3.0, 0.08, 0.0], [11.0, 0.1, 0.0]],
               scan=[[0.5, 0.12], [2.5, None], [2.6, 0.2]],
               truth=[[0.9, 0.0, 0.0, 0.0], [2.9, 0.8, 0.0, 0.0]])
    assert aj.speed_samples(rec) == [(0.12, 0.1)]  # t 3.0은 goal에서 0.2 m라 뺌
    assert aj.speed_samples(rec, goal_skip=0.1) == [(0.12, 0.1), (0.2, 0.08)]


def test_the_reason_needs_ten_percent_and_enough_samples():
    g = [(0.12, 0.080)] * 60
    assert aj.reason({aj.A3G: g, aj.H1: [(0.12, 0.089)] * 60}, aj.H1)[0] is True
    assert aj.reason({aj.A3G: g, aj.H1: [(0.12, 0.088)] * 60}, aj.H1)[0] is False  # 정확히 10 %는 넘지 않음
    assert aj.reason({aj.A3G: g, aj.H1: [(0.12, 0.1)] * 49}, aj.H1)[0] is None
    assert aj.reason({aj.A3G: g, aj.H1: [(0.2, 0.1)] * 60}, aj.H1)[0] is None  # 다른 구간 표본은 세지 않음


def test_safety_allows_five_mm_and_needs_every_scene():
    def st(c, a3g):
        return {sc: {aj.H2: {"gap_min": c}, aj.A3G: {"gap_min": a3g}} for sc in aj.SCENES}
    assert aj.safety(st(0.020, 0.025), aj.H2)[0] is True
    assert aj.safety(st(0.0199, 0.025), aj.H2)[0] is False
    part = st(0.03, 0.025)
    del part["v4s_side"]
    assert aj.safety(part, aj.H2)[0] is None


def test_the_same_must_item_failing_in_two_scenes_stops():
    cands = {aj.H1: {"failed": ["v4s_wide:3", "v4s_hall:3"]}, aj.H2: {"failed": ["v4s_wide:2", "v4s_two:3"]}}
    assert aj.same_fail_twice(cands) == [(aj.H1, "3")]
    assert aj.same_fail_twice({aj.H1: {"failed": ["v4s_wide:4", "v4s_two:4"]}}) == []  # 넉넉한 상한은 세지 않음


def test_a3g_failing_twice_does_not_stop_the_chain():
    """4.5절의 멈춤 대상은 후보(A3h1 · A3h2)다. A3g는 비교 기준."""
    assert aj.same_fail_twice({aj.A3G: {"failed": ["v4s_wide:1", "v4s_two:1"]}}) == []


def test_an_unknown_value_outranks_no_reason():
    assert aj.grade("판정 못 함", True, False) == "판정 못 함"
    assert aj.grade("통과", None, False) == "판정 못 함"
    assert aj.grade("통과", True, False) == "바꿀 이유 없음"
    assert aj.grade("미달", None, None) == "미달" and aj.grade("통과", False, None) == "미달"
    assert aj.grade("통과", True, True) == "통과"


def test_an_unseen_cart_in_the_reference_runs_blocks_the_candidate():
    used = {"v4s_two": [({"controller": aj.RPP, "cart_seen": False}, "A3h_two"),
                        ({"controller": aj.H1, "cart_seen": True}, "A3h_two")],
            "v4s_side": [({"controller": aj.A3G, "cart_seen": True}, "A3h_side")]}
    assert aj.unseen_why(used, aj.H1) and aj.unseen_why(used, aj.H2)
    used["v4s_two"][0][0]["cart_seen"] = True
    assert aj.unseen_why(used, aj.H1) == []


def test_a_supplement_cell_without_the_1cm_map_is_flagged(tmp_path):
    for name, extra in (("A3h_two", True), ("A3h_two_r1", False)):
        (tmp_path / name).mkdir()
        (tmp_path / name / "cell.txt").write_text(
            "cell x\n" + ("launch_extra nav_map_variant:=a1\n" if extra else ""), encoding="utf-8")
    used = [({"controller": aj.H1}, "A3h_two"), ({"controller": aj.H2}, "A3h_two_r1")]
    assert aj.bad_cond_cells(tmp_path, used) == {"A3h_two_r1": [aj.H2]}  # 그 칸 기록을 쓴 controller만
    assert aj.bad_cond_cells(tmp_path, used[:1]) == {}
    # 비교 기준(RPP · A3g) 기록이 그 칸에서 나왔으면 두 후보 모두 판정 못 함
    used.append(({"controller": aj.A3G}, "A3h_two_r1"))
    assert set(aj.bad_cond_cells(tmp_path, used)["A3h_two_r1"]) == {aj.H2, aj.A3G, aj.H1}


def test_pick_the_faster_passing_candidate_or_a3g():
    final = {aj.H1: {"grade": "통과", "time_mean": 12.0, "turn_mean": 3.0},
             aj.H2: {"grade": "통과", "time_mean": 11.5, "turn_mean": 3.5}}
    assert aj.pick(final) == aj.H2
    final[aj.H2]["time_mean"] = 12.0
    assert aj.pick(final) == aj.H1  # 같은 시간이면 회전이 짧은 쪽
    final[aj.H1]["grade"] = final[aj.H2]["grade"] = "판정 못 함"
    assert aj.pick(final) == aj.A3G


def test_a_cell_without_the_1cm_map_argument_is_flagged(tmp_path):
    (tmp_path / "cell.txt").write_text("cell x\nlaunch_extra nav_map_variant:=a1\n", encoding="utf-8")
    assert aj.cell_cond_ok(tmp_path)
    (tmp_path / "cell.txt").write_text("cell x\n", encoding="utf-8")
    assert not aj.cell_cond_ok(tmp_path)


# ---- 장면 · 칸 목록(기준 4.1 · 4.2절) ----
@pytest.mark.parametrize("copy, original", [("v4s_a3h.yaml", "docs/mppi_v2_v4s_2026-12-10.yaml"),
                                            ("v4s_two_a3h.yaml", "docs/mppi_v2_v4s_two_2026-12-10.yaml")])
def test_scene_copies_add_only_the_wait_and_the_back_controller(copy, original):
    a = yaml.safe_load((SCENES / copy).read_text(encoding="utf-8"))
    b = yaml.safe_load((REPO / original).read_text(encoding="utf-8"))
    assert a.pop("cart_seen_wait_s") == 10.0 and a.pop("back_controller") == "FollowPathGoal"
    assert a == b


def test_the_side_scene_is_the_real_cart_leg():
    cfg = mv.load(SCENES / "v4s_side_a3h.yaml")
    cart = cfg["movers"]["side_cart"]
    assert cart.size[:2] == (0.12, 0.10) and cart.path == ((0.859, 0.314),) and cart.speed == 0.0
    assert (cfg["start"]["x"], cfg["start"]["y"], cfg["goal"]["x"], cfg["goal"]["y"]) == (0.64, 0.24, 1.66, 0.15)
    statics, body = mt.arena_rects(), mt.footprint()
    shape = mv.mover_shape(cart, mv.pose_at(cart, 0.0))
    # 카트 북쪽 면이 진열대 W 남쪽 면(0.364)에 붙고, 남쪽 벽(0)까지 0.264 m
    assert max(p[1] for p in shape) == pytest.approx(0.364) and min(p[1] for p in shape) == pytest.approx(0.264)
    for pose in (cfg["start"], cfg["goal"]):
        foot = mv.to_world(body, pose["x"], pose["y"], math.radians(pose["yaw_deg"]))
        assert min(mv.poly_dist(foot, r) for r in statics + [shape]) > 0.02


def test_setup_fits_v2_analyze_to_five_runs_and_the_side_cart(monkeypatch):
    va = aj.va
    for mod, name in ((va, "REPS"), (va.sa, "REPS"), (va, "PASS_MIN"), (va, "V4S_TWO_SCENES"), (va, "V4S_TWO_BANDS")):
        monkeypatch.setattr(mod, name, getattr(mod, name))
    monkeypatch.setattr(va.sa, "SCENES", dict(va.sa.SCENES))
    aj.setup()
    assert (va.REPS, va.sa.REPS, va.PASS_MIN) == (5, 5, 4)
    assert va.V4S_TWO_BANDS["side_cart"] == ("남쪽", (0.0, 0.364)) and "v4s_side" in va.V4S_TWO_SCENES
    carts = va.v4s_two_carts("v4s_side")
    assert carts == [("side_cart", "남쪽", (0.799, 0.264, 0.919, 0.364), (0.0, 0.364))]


def test_the_plan_names_controllers_that_exist_in_its_override_files():
    lines = [ln for ln in (HERE.parent / "plan_a3h.txt").read_text(encoding="utf-8").splitlines()
             if ln and not ln.startswith("#")]
    cells = []
    for ln in lines:
        cell, scene_file, scen, ctls, reps, ovr = shlex.split(ln)
        cells.append(cell)
        assert reps == "5"
        assert scen in yaml.safe_load((REPO / scene_file).read_text(encoding="utf-8"))["scenarios"]
        listed = yaml.safe_load((REPO / ovr).read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]
        for c in ctls.split():
            assert c == "FollowPathGoal" or c in listed["controller_plugins"]
        # A3h2 파일(costmap을 바꿈)로 띄운 칸에는 그 후보 하나만
        if ovr.endswith("mppi_a3h2.yaml"):
            assert ctls == aj.H2
    assert cells == [f"{p}_{s}" for s in ("wide", "two", "hall", "side") for p in ("A3h", "A3h2")]
    assert [aj.CELL_OF[s] for s in aj.SCENES] == ["wide", "two", "hall", "side"]


# ---- CostCritic 근사 기록 도구(기준 2.3절) ----
def test_to_raw_undoes_the_publisher_table_within_three():
    for c in range(1, 253):
        assert abs(cc.to_raw(gt.occ(c)) - c) <= 3
    assert (cc.to_raw(99), cc.to_raw(100), cc.to_raw(-1), cc.to_raw(0)) == (253, 254, 255, 0)


def test_critic_cost_follows_the_cost_critic_rules():
    grid = (0.1, 0.0, 0.0, 3, 1, [gt.occ(200), 99, 100])
    assert cc.critic_cost([(0.05, 0.05)], grid, None)[0] == pytest.approx(cc.to_raw(gt.occ(200)))
    assert cc.critic_cost([(0.15, 0.05)], grid, None)[0] == 300.0
    assert cc.critic_cost([(0.25, 0.05)], grid, None) == (None, True)
    assert cc.critic_cost([(0.05, 0.05)], grid, (0.0, 0.0))[0] == 0.0  # goal 0.3 m 안은 더하지 않음


def test_future_samples_the_horizon_every_step():
    odom = [(t / 10, t / 100, 0.0) for t in range(0, 40)]
    pts = cc.future(odom, 0.0, horizon=0.3, step=0.1)
    assert [round(p[0], 3) for p in pts] == [0.0, 0.01, 0.02, 0.03]
    assert cc.future(odom, 3.85, horizon=0.3, step=0.1) == [(0.38, 0.0)]  # odom이 끝나면 멈춤(마지막 3.9)


# ---- 판 전 설정 확인(기준 5절) ----
def _local(k, r):
    loc = yaml.safe_load(chk.REPO.joinpath("pode/pode_nav_config/params/nav2_params.yaml").read_text(encoding="utf-8"))[
        "local_costmap"]["local_costmap"]["ros__parameters"]
    loc["inflation_layer"].update(cost_scaling_factor=k, inflation_radius=r)
    return loc


def test_check_setup_wants_the_inflation_to_cover_the_footprint():
    """CostCritic은 중심 비용 < 1인 점을 발자국 검사 없이 넘긴다(jazzy cost_critic.cpp score). 그래서 팽창 반지름 ≥ 외접 반지름,
    외접 거리의 비용 ≥ 1이어야 한다. 19시 첫 설계 0.07은 둘 다 어긋난다."""
    assert len(chk.inflation_covers_footprint(_local(100.0, 0.07))) == 2
    assert chk.inflation_covers_footprint(_local(100.0, 0.0875)) == []
    assert chk.inflation_covers_footprint(_local(3.0, 0.15)) == []
    assert len(chk.inflation_covers_footprint(_local(200.0, 0.0875))) == 1  # 외접 거리 비용이 0으로 잘림


def test_check_setup_counts_the_nav2_default_padding_and_a_disabled_inflation_layer():
    """Codex 12-11 19:5x: footprint_padding이 없으면 Nav2 Jazzy 기본 0.01이 붙어 외접 반지름이 0.0875를 넘고,
    팽창 층이 꺼졌거나 plugins에 없으면 중심 칸에 비용이 생기지 않는다. 둘 다 판을 막아야 한다."""
    loc = _local(100.0, 0.0875)
    del loc["footprint_padding"]
    assert any("외접" in x for x in chk.inflation_covers_footprint(loc))
    loc = _local(100.0, 0.0875)
    loc["inflation_layer"]["enabled"] = False
    assert any("enabled" in x for x in chk.inflation_covers_footprint(loc))
    loc = _local(100.0, 0.0875)
    loc["plugins"] = [p for p in loc["plugins"] if p != "inflation_layer"]
    assert any("plugins" in x for x in chk.inflation_covers_footprint(loc))
    params = yaml.safe_load(chk.REPO.joinpath("pode/pode_nav_config/params/nav2_params.yaml").read_text(encoding="utf-8"))
    params["local_costmap"]["local_costmap"]["ros__parameters"].update(resolution=0.0125, width=2, height=2)
    params["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"] = (
        "[[0.056, 0.056], [0.056, -0.056], [-0.056, -0.056], [-0.056, 0.056]]")
    del params["local_costmap"]["local_costmap"]["ros__parameters"]["footprint_padding"]
    assert any("padding" in x for x in chk.narrow_gap(params))


def test_check_setup_names_what_is_not_the_narrow_gap_costmap():
    params = yaml.safe_load(chk.REPO.joinpath("pode/pode_nav_config/params/nav2_params.yaml").read_text(encoding="utf-8"))
    loc = params["local_costmap"]["local_costmap"]["ros__parameters"]
    glo = params["global_costmap"]["global_costmap"]["ros__parameters"]
    loc.update(resolution=0.0125, width=2, height=2)
    glo["footprint"] = "[[0.056, 0.056], [0.056, -0.056], [-0.056, -0.056], [-0.056, 0.056]]"
    assert chk.narrow_gap(params) == []
    loc["resolution"] = 0.025
    loc["inflation_layer"]["cost_scaling_factor"] = 15.0
    assert len(chk.narrow_gap(params)) == 2
    # A3h2 값(기준 3절)의 전제인 local 발자국(inscribed 0.040) · padding 0도 설치본에서 확인한다
    loc.update(resolution=0.0125)
    loc["inflation_layer"]["cost_scaling_factor"] = 3.0
    assert chk.narrow_gap(params) == []
    loc["footprint_padding"] = 0.01
    loc["footprint"] = "[[0.05, 0.05], [0.05, -0.05], [-0.05, -0.05], [-0.05, 0.05]]"
    assert len(chk.narrow_gap(params)) == 2


def test_the_sim_merge_changes_only_the_local_inflation_for_a3h2(monkeypatch):
    """시뮬 launch가 덮어쓰기를 합친 결과(ROS launch가 있는 WSL에서만): local 팽창 A3h 3.0 · 0.15, A3h2 100.0 · 0.0875,
    controller 블록은 같다."""
    pytest.importorskip("launch_ros")
    sys.path[:0] = [str(REPO / "sim" / "fleet_gz_sim"), str(REPO / "pc" / "fleet_core")]
    from fleet_gz_sim import launch_parts
    monkeypatch.setattr(launch_parts, "avoidance_file",
                        lambda: REPO / "pode" / "pode_avoidance" / "params" / "avoidance.yaml")
    base = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
    assert chk.overrides(base) == []
    merged = chk.merged(base, chk.OVR / "mppi_a3h2.yaml")
    glo = merged["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]
    assert glo["cost_scaling_factor"] == 15.0  # 전역은 원래 15(바꾸지 않음)
    loc = merged["local_costmap"]["local_costmap"]["ros__parameters"]
    assert (loc["inflation_layer"]["cost_scaling_factor"], loc["inflation_layer"]["inflation_radius"]) == (100.0, 0.0875)
    assert loc["inflation_layer"]["plugin"] == "nav2_costmap_2d::InflationLayer"  # 깊게 합쳐 층이 그대로
    assert (loc["resolution"], loc["footprint"]) == (0.0125, yaml.safe_load(base.read_text(encoding="utf-8"))[
        "local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
