"""사람 모형 Gazebo 판 도구: 칸 목록, 판정(가짜 기록), 실행 스크립트 --dry-run."""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / "tools" / "person_model_gz"
sys.path.insert(0, str(TOOL))

import person_cells as cl  # noqa: E402
import person_judge as pj  # noqa: E402

D2_HALL = [[0.0, 0.0, 1.98, 0.775], [0.0, 0.775, 0.5, 0.79], [1.48, 0.775, 1.98, 0.79]]
BODY = [[0.07, 0.06], [0.07, -0.06], [-0.07, -0.06], [-0.07, 0.06]]
WALL0 = 1000.0  # 벽시계 = 시뮬 + 1000
STOP_T = 1.45
BASE_MEAN = 15.0


# ---- 가짜 기록 ----
def track(points, speed=0.1, t=0.0, hz=50):
    """[(x, y) 또는 ('wait', 초)]를 speed로 따라간 [(t, x, y, yaw)]."""
    rows, here = [], points[0]
    rows.append([t, here[0], here[1], 0.0])
    for p in points[1:]:
        if p[0] == "wait":
            end = t + p[1]
            while t + 1 / hz <= end:
                t += 1 / hz
                rows.append([t, here[0], here[1], 0.0])
            t = end
            continue
        n = max(1, int(math.dist(here, p) / speed * hz))
        for k in range(1, n + 1):
            f = k / n
            rows.append([t + f * math.dist(here, p) / speed,
                         here[0] + f * (p[0] - here[0]), here[1] + f * (p[1] - here[1]), 0.0])
        t, here = rows[-1][0], p
    return rows


def log(t, text):
    return [t, t + WALL0, text]


def make(scene="p_stay", leg="nav_goal", detour_y=0.60, plan_gap=3.3, stop=True,
         by_lidar=False, cut=False, fallback_after_cut=False):
    s = cl.SCENES[scene]
    stop_x = 0.35
    logs, events = [], {}
    if stop:
        go = STOP_T + plan_gap + 0.3
        pts = [(0.20, 0.40), (stop_x, 0.40), ("wait", go - 1.5),
               (0.55, detour_y), (1.30, detour_y), (1.50, 0.40), (1.70, 0.40)]
        by = " by=lidar" if by_lidar else ""
        logs += [log(STOP_T, f"PERSON_STOP kind=person along=0.61 at=(1.00,0.40){by}"),
                 log(STOP_T + plan_gap, "PERSON_PLAN kind=person try=1 to=(1.34,0.40)"),
                 log(STOP_T + plan_gap + 0.1,
                     "PERSON_DETOUR kind=person length=1.50 controller=FollowPathGoal")]
        if cut:
            events["vision_cut"] = STOP_T + cl.CUT_AFTER_S
            events["vision_cut_pids"] = 1
        if fallback_after_cut:
            logs.append(log(STOP_T + cl.CUT_AFTER_S + 0.6,
                            "PERSON_FALLBACK why=vision_lost count=1"))
    else:  # 서지 않고 비켜 지나감
        pts = [(0.20, 0.40), (0.70, 0.40), (0.85, 0.55), (1.15, 0.55), (1.30, 0.40),
               (1.70, 0.40)]
    rows = track(pts)
    t1 = rows[-1][0]
    if stop:
        logs.append(log(t1 - 2.0, f"PERSON_REJOIN kind=person after={t1 - 2.0 - STOP_T:.1f}s"))
    shape, size = cl.obj_shape("person")
    return {
        "cell": f"{scene}_rpp", "scene": scene, "leg": leg, "ctl": "rpp", "trial": 0,
        "layout": "d2", "start": list(s.start), "goal": list(s.goal),
        "route": [list(p) for p in s.route], "t0": 0.0, "t1": t1, "rtf": 1.0,
        "truth": rows, "cmd": [[r[0], 0.1, 0.0] for r in rows],
        "states": [[0.0, "MOVING", ""]], "plans": [[0.0, [[0.20, 0.40], [1.70, 0.40]]]],
        "plans_kept": [], "logs": logs, "events": events,
        "object": {"kind": "person", "shape": shape, "size": size, "pose": [1.00, 0.40, 0.0]},
        "object_track": [], "footprint": BODY, "zone_rects": D2_HALL,
        "params": {"wait_s": 3.0, "cart_settle_s": 1.2, "stop_m": 0.65},
        "result": {"done": True, "success": True, "reason": ""},
        "start_ok": True, "amcl_start_err_m": 0.01, "scene_errors": 0,
    }


def failed(rec):
    return set(pj.failed(pj.judge_trial(rec, BASE_MEAN)))


# ---- 기준 문서 1-1의 넷: 틀린 셋만 걸린다 ----
def test_a_normal_detour_passes_everything():
    v = pj.judge_trial(make(), BASE_MEAN)
    assert pj.failed(v) == [], v
    assert v["detour_controllers"][1] == ["FollowPathGoal"]


def test_a_contact_fails_g1():
    bad = failed(make(detour_y=0.44))
    assert "G1" in bad
    assert "contact" in pj.judge_trial(make(detour_y=0.44), BASE_MEAN)["G1"][1]


def test_a_detour_without_waiting_fails_g4():
    assert failed(make(plan_gap=0.5)) == {"G4"}


def test_a_detour_outside_the_zone_fails_g6():
    assert failed(make(detour_y=0.80)) == {"G6"}


# ---- 비전 끊김 넷: 실패 둘만 걸린다 ----
def test_v_cut_standing_then_detour_after_wait_passes():
    assert failed(make("v_cut", cut=True)) == set()


def test_v_cut_with_fallback_fails_g10():
    assert failed(make("v_cut", cut=True, fallback_after_cut=True)) == {"G10"}


def test_v_off_fp_stopping_by_lidar_passes():
    rec = make("v_off_fp", leg="follow_path", by_lidar=True)
    assert failed(rec) == set()


def test_v_off_fp_passing_without_stop_fails_g11():
    bad = failed(make("v_off_fp", leg="follow_path", stop=False))
    assert {"G2", "G11a", "G11b"} <= bad
    assert "G1" not in bad and "G6" not in bad


# ---- 그 밖 ----
def test_a_stop_without_by_lidar_fails_g11a_only():
    assert failed(make("v_off_fp", leg="follow_path")) == {"G11a"}


def test_a_missing_field_is_g0_only():
    rec = make()
    del rec["truth"]
    assert pj.judge_trial(rec) == {"G0": [False, "missing truth"], "contact": [None, False]}


def test_a_nav_goal_leg_without_plans_is_g0():
    rec = make()
    rec["plans"] = []
    assert pj.failed(pj.judge_trial(rec)) == ["G0"]


def test_g2_uses_the_latest_nav2_plan_on_nav_goal_legs():
    rec = make()
    rec["truth"] = [[t, x, y + (0.05 if t < 1.0 else 0.0), yaw] for t, x, y, yaw in rec["truth"]]
    assert "G2" in failed(rec)  # 곧은 길에서 5 cm
    # 그 순간 받은 길이 그 줄이고, 1.0 s에 곧은 길을 다시 받는다
    rec["plans"] = [[0.0, [[0.20, 0.45], [0.90, 0.45]]], [1.0, [[0.20, 0.40], [1.70, 0.40]]]]
    assert "G2" not in failed(rec)


def test_mppi_trials_below_rtf_09_are_discarded_and_counted(tmp_path):
    cell = tmp_path / "p_stay_mppi"
    cell.mkdir()
    for k in range(10):
        rec = make()
        rec.update(cell="p_stay_mppi", ctl="mppi", trial=k)
        (cell / f"trial_{k}.json").write_text(json.dumps(rec))
    slow = make()
    slow.update(cell="p_stay_mppi", ctl="mppi", trial=10, rtf=0.85)
    (cell / "trial_10.json").write_text(json.dumps(slow))
    out = pj.judge_cell("p_stay_mppi", pj.load_cell(cell), BASE_MEAN)
    assert out["discarded"] == 1 and out["judged"] == 10
    assert out["pass"] is True


def test_cell_rules_allow_one_failure_where_the_criteria_say_so(tmp_path):
    recs = [make() for _ in range(9)] + [make(plan_gap=0.5)]
    out = pj.judge_cell("p_stay_rpp", recs, BASE_MEAN)
    assert out["criteria"]["G4"] == {"pass": True, "fails": 1, "allow": 1}
    recs[0] = make(plan_gap=0.5)
    assert pj.judge_cell("p_stay_rpp", recs, BASE_MEAN)["pass"] is False


def test_a_cell_with_fewer_trials_than_planned_does_not_pass():
    assert pj.judge_cell("p_stay_rpp", [make()] * 5, BASE_MEAN)["pass"] is False


def test_early_stop_on_contact_and_on_the_same_failure_twice():
    ok = pj.judge_trial(make(), BASE_MEAN)
    hit = pj.judge_trial(make(detour_y=0.44), BASE_MEAN)
    nowait = pj.judge_trial(make(plan_gap=0.5), BASE_MEAN)
    assert pj.early_stop([ok, hit], 0) == "contact"
    assert pj.early_stop([ok, nowait], 0) == ""
    # 사용자 12-10 저녁: 같은 실패가 두 번이면 판 전체를 멈추고 보고한다
    assert pj.early_stop([nowait, ok, nowait], 0) == "same failure twice G4"
    assert pj.early_stop([nowait, ok, nowait], 0).startswith(pj.SAME_TWICE)
    assert pj.early_stop([ok], 4).startswith("more than 3")


def test_g3_needs_the_person_to_leave_and_the_robot_to_restart():
    rec = make("p_leave")
    rec["logs"] = [r for r in rec["logs"] if "PERSON_STOP" in r[2]]
    rec["logs"].append(log(5.0, "PERSON_RESUME kind=person after=3.5s"))
    rec["truth"] = track([(0.20, 0.40), (0.35, 0.40), ("wait", 5.0 - 1.5), (1.70, 0.40)])
    rec["t1"] = rec["truth"][-1][0]
    rec["events"] = {"leave_start": STOP_T + 1.5, "leave_end": STOP_T + 3.5}
    rec["object_track"] = [[STOP_T + 1.5 + k * 0.1, 1.0, 0.40 + 0.015 * k] for k in range(21)]
    v = pj.judge_trial(rec, BASE_MEAN)
    assert v["G3"][0] is True, v["G3"]
    rec["events"] = {}
    assert pj.judge_trial(rec, BASE_MEAN)["G3"][0] is False


# ---- pode_fsm 12-11 로그 형식(폭 width=, 미룸 PERSON_DEFER)도 판정 코드(2f7704bb)가 그대로 읽는다 ----
def with_width(rec):
    def new(text):  # 라이다로 선 줄은 by=lidar만(폭 없음), 비전으로 선 줄 끝에 width=
        if "by=lidar" in text:
            return text
        return text + " width=0.27" if text.startswith("PERSON_STOP ") else text
    rec["logs"] = [[t, w, new(text)] for t, w, text in rec["logs"]]
    return rec


def test_the_width_field_parses_beside_the_old_fields():
    head, f = pj.parse_line("PERSON_STOP kind=person along=0.54 at=(0.95,0.39) width=0.27")
    assert head == "PERSON_STOP"
    assert f == {"kind": "person", "along": "0.54", "at": "(0.95,0.39)", "width": "0.27"}
    head, f = pj.parse_line("PERSON_RESUME kind=person after=2.3s width=0.12")
    assert (head, f["after"], f["width"]) == ("PERSON_RESUME", "2.3s", "0.12")


@pytest.mark.parametrize("scene,leg,kw", [("p_stay", "nav_goal", {}),
                                         ("v_off_fp", "follow_path", {"by_lidar": True}),
                                         ("v_cut", "nav_goal", {"cut": True})])
def test_the_width_field_changes_no_verdict(scene, leg, kw):
    old = pj.judge_trial(make(scene, leg=leg, **kw), BASE_MEAN)
    rec = with_width(make(scene, leg=leg, **kw))
    assert any("width=" in text for _, _, text in rec["logs"]) or kw.get("by_lidar")
    new = pj.judge_trial(rec, BASE_MEAN)
    assert new == old and pj.failed(new) == []


def test_g3_reads_the_new_resume_line_and_ignores_a_defer_line():
    rec = make("p_leave")
    rec["logs"] = [r for r in rec["logs"] if "PERSON_STOP" in r[2]]
    rec["logs"] += [log(4.45, "PERSON_DEFER kind=person why=leaving max=2.0s"),
                    log(5.0, "PERSON_RESUME kind=person after=3.5s width=0.12")]
    rec = with_width(rec)
    rec["truth"] = track([(0.20, 0.40), (0.35, 0.40), ("wait", 5.0 - 1.5), (1.70, 0.40)])
    rec["t1"] = rec["truth"][-1][0]
    rec["events"] = {"leave_start": STOP_T + 1.5, "leave_end": STOP_T + 3.5}
    rec["object_track"] = [[STOP_T + 1.5 + k * 0.1, 1.0, 0.40 + 0.015 * k] for k in range(21)]
    v = pj.judge_trial(rec, BASE_MEAN)
    assert v["G3"][0] is True, v["G3"]
    assert v["G2"][0] is True, v["G2"]


# ---- G13 같은 사람 앞 섰다 → 다시 가기 되풀이(사용자 12-11 22:00 결정, 판 전에 더함) ----
REAL_2008 = ROOT / "results" / "2026-12-11" / "person_model_gz_check_2008"


def real(cell, n):
    return json.loads((REAL_2008 / cell / f"trial_{n}.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("cell,n,ok,count", [("p_leave_rpp", 0, True, 1),
                                             ("p_leave_rpp", 1, False, None),
                                             ("v_cut_rpp", 0, False, 2),
                                             ("v_cut_rpp", 1, False, 2)])
def test_g13_on_the_real_2008_records(cell, n, ok, count):
    v = pj.judge_trial(real(cell, n), BASE_MEAN)
    assert v["G13"][0] is ok, v["G13"]
    if count is not None:
        assert v["G13"][1] == f"re-stops {count}"


@pytest.mark.parametrize("n", [0, 1])
def test_g13_is_not_judged_on_the_real_2008_base_trials(n):
    rec = real("base_nav_rpp", n)
    assert "G13" not in pj.judge_trial(rec, BASE_MEAN)
    assert pj.g13(rec) == (True, "re-stops 0")


def restops(k, by_lidar=False):
    rec = make()
    by = " by=lidar" if by_lidar else " width=0.27"
    for i in range(k):  # 첫 STOP 뒤, PLAN 전에 다시 가기 → 다시 서기 k번
        t = STOP_T + 0.5 + 0.1 * i
        rec["logs"] += [log(t, "PERSON_RESUME kind=person after=0.5s width=0.12"),
                        log(t + 0.05, f"PERSON_STOP kind=person along=0.60 at=(1.00,0.40){by}")]
    return rec


def test_g13_passes_one_re_stop_and_fails_two():
    one = pj.judge_trial(restops(1), BASE_MEAN)
    assert one["G13"] == [True, "re-stops 1"]
    two = pj.judge_trial(restops(2, by_lidar=True), BASE_MEAN)
    assert two["G13"] == [False, "re-stops 2"]
    assert pj.judge_trial(make(), BASE_MEAN)["G13"] == [True, "re-stops 0"]


@pytest.mark.parametrize("go", ["PERSON_REJOIN kind=person", "PERSON_FALLBACK kind=person by=lidar"])
def test_g13_counts_a_stop_after_a_rejoin_or_fallback_as_a_re_stop(go):
    # 우회 뒤 합류(REJOIN)나 라이다 흐름(FALLBACK)으로 다시 간 뒤 같은 사람 앞에서 다시 서도 되풀이다(Codex 12-11 22:05)
    rec = make()
    for i in range(2):
        t = STOP_T + 5.0 + 1.0 * i
        rec["logs"] += [log(t, go), log(t + 0.5, "PERSON_STOP kind=person along=0.60 at=(1.00,0.40) width=0.27")]
    assert pj.judge_trial(rec, BASE_MEAN)["G13"] == [False, "re-stops 2"]


def test_g13_applies_to_every_judged_scene_with_a_person_and_allows_no_failure():
    want = {"p_leave", "p_stay", "p_stay_fp", "p_noroom", "v_cut", "v_off_fp", "v_off"}
    got = {name for name, rules in pj.RULES.items() if ("G13", 0) in rules}
    assert got == want
    assert want == {n for n, s in cl.SCENES.items() if s.obj == "person" and pj.RULES[n]}


# ---- 칸 목록 ----
def test_every_cell_and_trial_count_of_section_3():
    got = {c.id: c.trials for c in cl.cells()}
    assert len(got) == 26
    assert got["p_leave_rpp"] == got["p_stay_mppi"] == got["cart_rpp"] == 10
    assert got["p_stay_fp_mppi"] == got["v_off_fp_rpp"] == 5
    for name in ("p_noroom", "v_cut", "v_off", "ref_off"):
        assert got[f"{name}_rpp"] == got[f"{name}_mppi"] == 3
    for name in ("base", "base_voff"):
        for leg in ("nav", "fp"):
            assert got[f"{name}_{leg}_rpp"] == got[f"{name}_{leg}_mppi"] == 3
    order = [c.scene.name for c in cl.cells()]
    assert [n for i, n in enumerate(order) if n not in order[:i]] == cl.ORDER
    assert [c.ctl for c in cl.cells()][:2] == ["rpp", "mppi"]


def test_launch_args_turn_on_the_near_filter_and_mppi_only_in_mppi_cells():
    rpp = cl.launch_args(cl.cell_by_id("p_stay_rpp"))
    assert "lidar_near_filter:=true" in rpp and not any("nav_overrides" in a for a in rpp)
    mppi = cl.launch_args(cl.cell_by_id("p_stay_mppi"), "/x.yaml")
    assert {"nav_overrides:=/x.yaml", "mppi_auto:=false",
            f"fsm_controller_id:={cl.MPPI_CONTROLLER}"} <= set(mppi)
    with pytest.raises(ValueError):
        cl.launch_args(cl.cell_by_id("p_stay_mppi"))
    voff = cl.launch_args(cl.cell_by_id("v_off_fp_rpp"))
    assert "vision_detections:=false" in voff and "fsm_person_watch:=true" in voff
    assert "fsm_person_watch:=false" in cl.launch_args(cl.cell_by_id("ref_off_rpp"))


def test_resume_straight_is_on_where_the_person_watch_is_and_cut_lidar_resume_stays_default():
    for c in cl.cells():
        args = cl.launch_args(c, "/x.yaml")
        on = "fsm_person_resume_straight:=true" in args
        assert on is c.scene.watch, c.id
        assert ("fsm_person_resume_straight:=false" in args) is (not c.scene.watch), c.id
        assert not any(a.startswith("fsm_person_cut_lidar_resume") for a in args), c.id
    import dataclasses
    flip = dataclasses.replace(cl.cell_by_id("v_cut_rpp"), cut_lidar_resume=False)
    assert "fsm_person_cut_lidar_resume:=false" in cl.launch_args(flip)


def test_every_scene_route_stays_in_hall():
    for s in cl.SCENES.values():
        rects = D2_HALL if s.layout == "d2" else None
        if rects:
            assert all(pj.zone_out(rects, p) == 0.0 for p in s.route)


def test_dry_run_lists_every_cell_and_starts_nothing():
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--dry-run", "--domain", "97",
                          "--out", "/nonexistent/person"], capture_output=True, text=True,
                         timeout=60)
    assert out.returncode == 0, out.stderr
    for c in cl.cells():
        assert f"cell {c.id} trials {c.trials}" in out.stdout
    assert "ros2 launch fleet_gz_sim one_pode.launch.py" in out.stdout
    assert not Path("/nonexistent/person").exists()


# 시뮬 launch(isolation.py)는 도메인 43~101만 받는다. 140번대는 Gazebo가 뜨지 않는다(12-10 첫 판)
@pytest.mark.parametrize("domain", ["61", "95", "100", "144"])
def test_run_refuses_a_domain_outside_96_to_99(domain):
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--dry-run", "--domain", domain],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode != 0 and "96~99" in out.stderr


# ---- 검토 뒤 더함: 판정할 수 없는 판, 끊기 실패, 길 고르기, 칸 빠짐 ----
@pytest.mark.parametrize("key, value", [("cmd", []), ("states", []), ("footprint", []),
                                        ("start_ok", False), ("amcl_start_err_m", None),
                                        ("amcl_start_err_m", 0.05), ("scene_errors", 1)])
def test_an_empty_record_or_a_bad_start_is_g0(key, value):
    rec = make()
    rec[key] = value
    assert pj.failed(pj.judge_trial(rec, BASE_MEAN)) == ["G0"]


def test_a_vision_cut_that_stopped_no_process_fails_g10():
    rec = make("v_cut", cut=True)
    rec["events"]["vision_cut_pids"] = 0
    assert failed(rec) == {"G10"}


def test_the_latest_of_plan_and_plan_kept_is_the_original_path():
    rec = make()
    rec["plans_kept"] = [[0.0, [[0.20, 0.30], [1.70, 0.30]]]]
    rec["plans"] = [[0.5, [[0.20, 0.40], [1.70, 0.40]]]]
    assert pj.plan_at(rec, 1.0) == [[0.20, 0.40], [1.70, 0.40]]
    assert pj.plan_at(rec, 0.2) == [[0.20, 0.30], [1.70, 0.30]]


def test_a_contact_in_a_discarded_trial_still_stops_the_cell():
    ok = pj.judge_trial(make(), BASE_MEAN)
    hit = pj.judge_trial(make(detour_y=0.44), BASE_MEAN)
    assert pj.early_stop([ok], 1, [hit]) == "contact"


def test_missing_cells_fail_the_whole_judgement_unless_partial(tmp_path):
    cell = tmp_path / "p_stay_fp_rpp"
    cell.mkdir()
    for k in range(5):
        (cell / f"trial_{k}.json").write_text(json.dumps(make("p_stay_fp", leg="follow_path")))
    result = pj.judge_root(tmp_path)
    assert "base_nav_rpp" in result["missing"] and len(result["missing"]) == 25
    assert pj.main([str(tmp_path)]) == 1
    assert pj.main([str(tmp_path), "--partial"]) == 0


# ---- 검토 2회차 뒤 더함: G0 판의 접촉, 참고 칸의 G0, 음수 PID ----
def test_a_contact_in_a_trial_that_is_also_g0_still_stops_the_cell():
    rec = make(detour_y=0.44)
    rec["scene_errors"] = 1
    v = pj.judge_trial(rec, BASE_MEAN)
    assert pj.failed(v) == ["G0"]
    assert pj.early_stop([v], 0) == "contact"
    assert pj.early_stop([], 1, [v]) == "contact"


def test_a_contact_in_the_reference_cell_stops_it():
    rec = make("ref_off", detour_y=0.44)
    assert pj.early_stop([pj.judge_trial(rec, BASE_MEAN)], 0) == "contact"


def test_a_g0_trial_fails_the_reference_cell():
    good = [make("ref_off") for _ in range(3)]
    assert pj.judge_cell("ref_off_rpp", good, BASE_MEAN)["pass"] is None
    bad = [make("ref_off") for _ in range(3)]
    bad[1]["start_ok"] = False
    assert pj.judge_cell("ref_off_rpp", bad, BASE_MEAN)["pass"] is False


def test_a_negative_pid_count_fails_g10():
    rec = make("v_cut", cut=True)
    rec["events"]["vision_cut_pids"] = -1
    assert failed(rec) == {"G10"}


# ---- 검토 3회차 뒤 더함: 같은 실패 두 번이 접촉 · 재시도 · 다시 돌리기에서 새지 않게 ----
def test_the_same_failure_twice_wins_over_a_contact():
    near = pj.judge_trial(make(detour_y=0.52), BASE_MEAN)  # G1 거리만 실패
    hit = pj.judge_trial(make(detour_y=0.44), BASE_MEAN)
    assert pj.early_stop([near, hit], 0) == "same failure twice G1"


def test_failures_of_an_aborted_attempt_count_toward_the_same_failure_twice(tmp_path):
    nowait = make(plan_gap=0.5)
    old = tmp_path / "aborted_p_stay_rpp_190000"
    old.mkdir()
    (old / "trial_0.json").write_text(json.dumps(nowait), encoding="utf-8")
    (tmp_path / "aborted_p_leave_rpp_190000").mkdir()
    (tmp_path / "aborted_p_leave_rpp_190000" / "trial_0.json").write_text(
        json.dumps(nowait), encoding="utf-8")
    prior, _ = pj.prior_split(pj.prior_records(tmp_path, "p_stay_rpp"), BASE_MEAN)
    assert [pj.failed(v) for v in prior] == [["G4"]]
    now = pj.judge_trial(make(plan_gap=0.5), BASE_MEAN)
    assert pj.early_stop([now], 0, prior=prior) == "same failure twice G4"
    assert pj.early_stop([now], 0) == ""


def test_a_rerun_refuses_after_a_same_failure_twice_stop(tmp_path):
    cell = tmp_path / "p_stay_rpp"
    cell.mkdir()
    (cell / "EARLY_STOP").write_text("same failure twice G4\nloadavg 1\n", encoding="utf-8")
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--domain", "98",
                          "--out", str(tmp_path)], capture_output=True, text=True, timeout=120)
    assert out.returncode == 6
    assert "same failure twice" in out.stdout + out.stderr


# ---- 12-10 19:26 첫 Gazebo 시도 뒤 더함: 칸마다 첫 판이 시작 자리를 못 잡음(G0) ----
def test_the_warm_up_waits_for_gazebo_pose_initialpose_subscriber_and_amcl():
    import person_run as pr
    assert pr.not_ready(gz_seen=False, init_subs=1, at_start=True, amcl_err=0.01) == "gz pose"
    assert pr.not_ready(gz_seen=True, init_subs=0, at_start=True, amcl_err=0.01) == \
        "initialpose subscriber"
    assert pr.not_ready(gz_seen=True, init_subs=1, at_start=False, amcl_err=0.01) == "at start"
    assert pr.not_ready(gz_seen=True, init_subs=1, at_start=True, amcl_err=None) == "amcl"
    assert pr.not_ready(gz_seen=True, init_subs=1, at_start=True, amcl_err=0.05) == "amcl"
    assert pr.not_ready(gz_seen=True, init_subs=1, at_start=True, amcl_err=0.02) == ""


def test_waits_have_a_wall_clock_cap_when_the_sim_clock_stops():
    import person_run as pr
    assert pr.wall_limit(2.0) == 10.0
    assert pr.wall_limit(10.0) == 50.0


def test_only_an_amcl_pose_received_after_the_initialpose_counts():
    import person_run as pr
    assert pr.fresh_amcl_error(None, None, (0.2, 0.4), after=1.0) is None
    assert pr.fresh_amcl_error((0.2, 0.4), 5.0, (0.2, 0.41), after=6.0) is None
    assert pr.fresh_amcl_error((0.2, 0.4), 5.0, None, after=4.0) is None
    assert abs(pr.fresh_amcl_error((0.2, 0.4), 5.0, (0.2, 0.41), after=4.0) - 0.01) < 1e-9
    # 순번으로 센다: initialpose 때 순번과 같으면 그 전에 받은 값이다
    assert pr.fresh_amcl_error((0.2, 0.4), 5, (0.2, 0.41), after=5) is None


# ---- 12-10 19:46 셋째 시도 뒤 더함: 장면 호출이 판 노드를 붙잡아 heartbeat가 끊김 ----
def test_the_heartbeat_keeps_beating_while_the_main_thread_blocks():
    import time as _t
    import person_run as pr
    beats = []
    hb = pr.Heartbeat(lambda: beats.append(_t.monotonic()), period_s=0.05)
    hb.start()
    _t.sleep(0.5)  # gz 호출로 막힌 판 노드 흉내
    hb.stop()
    n = len(beats)
    assert n >= 7
    assert max(b - a for a, b in zip(beats, beats[1:])) < 0.2
    _t.sleep(0.15)
    assert len(beats) == n  # 멈춘 뒤에는 더 내지 않는다


def test_scene_calls_wait_as_long_as_the_robot_teleport():
    import person_run as pr
    assert pr.SCENE_CALL_MS == pr.TELEPORT_CALL_MS == 2000


def test_the_run_takes_a_trials_override_for_a_short_check():
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--dry-run", "--domain", "97",
                          "--trials", "2", "--only", "p_leave_rpp", "v_cut_rpp"],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    assert "cell p_leave_rpp trials 2" in out.stdout and "cell v_cut_rpp trials 2" in out.stdout


# ---- 검토 뒤 더함: 확인 판 검사 ----
def _smoke(tmp_path, per_cell=2, **extra):
    for c in ("p_leave_rpp", "v_cut_rpp"):
        (tmp_path / c).mkdir()
        for k in range(per_cell):
            rec = make("v_cut", cut=True) if c.startswith("v_cut") else make("p_leave")
            (tmp_path / c / f"trial_{k}.json").write_text(json.dumps(rec), encoding="utf-8")
    return tmp_path


def test_a_clean_short_check_passes(tmp_path):
    assert pj.smoke_problems(_smoke(tmp_path), ["p_leave_rpp", "v_cut_rpp"], 2) == []


def test_a_short_check_counts_only_finished_trials_of_each_cell(tmp_path):
    root = _smoke(tmp_path, per_cell=1)
    (root / "aborted_p_leave_rpp_200000").mkdir()
    (root / "aborted_p_leave_rpp_200000" / "trial_0.json").write_text(
        json.dumps(make("p_leave")), encoding="utf-8")
    probs = pj.smoke_problems(root, ["p_leave_rpp", "v_cut_rpp"], 2)
    assert any("p_leave_rpp" in p and "1/2" in p for p in probs)


def test_a_short_check_fails_on_g0_early_stop_or_a_broken_record(tmp_path):
    root = _smoke(tmp_path)
    bad = make("p_leave")
    bad["scene_errors"] = 3
    (root / "p_leave_rpp" / "trial_1.json").write_text(json.dumps(bad), encoding="utf-8")
    (root / "v_cut_rpp" / "EARLY_STOP").write_text("contact\n", encoding="utf-8")
    probs = pj.smoke_problems(root, ["p_leave_rpp", "v_cut_rpp"], 2)
    assert any("G0" in p for p in probs) and any("EARLY_STOP" in p for p in probs)
    (root / "p_leave_rpp" / "trial_0.json").write_text("{not json", encoding="utf-8")
    assert any("read" in p for p in pj.smoke_problems(root, ["p_leave_rpp"], 2))


@pytest.mark.parametrize("n", ["0", "00", "x", "-1"])
def test_the_trials_override_refuses_zero_and_junk(n):
    out = subprocess.run(["bash", str(TOOL / "run_person_gz.sh"), "--dry-run", "--domain", "97",
                          "--trials", n, "--only", "p_leave_rpp"],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 2


# ---- 12-10 20:24 다섯째 시도 뒤 더함: gz 요청이 GIL을 쥔 채 기다려 판 노드 전체가 멈춤 ----
def _beats_during(hb_beats, w, d):
    got = [b for b in hb_beats if w <= b <= w + d]
    return len(got), max((b - a for a, b in zip(got, got[1:])), default=math.inf)


def _call_with_heartbeat(client, timeout_ms, req=None):
    import time as _t
    import person_run as pr
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    beats, ticks = [], []
    hb = pr.Heartbeat(lambda: beats.append(_t.monotonic()), period_s=0.05)
    hb.start()
    w = _t.monotonic()
    ok, rep = client.request("/world/nope_person_test/set_pose_vector", req or Pose_V(), Boolean,
                             timeout_ms, idle=lambda: (ticks.append(_t.monotonic()), _t.sleep(0.01)))
    d = _t.monotonic() - w
    hb.stop()
    return ok, rep, d, _beats_during(beats, w, d), _beats_during(ticks, w, d)


def test_a_gz_call_held_for_2_s_keeps_heartbeat_and_spin_going():
    import fake_gz_helper
    import gz_helper
    client = gz_helper.GzClient(target=fake_gz_helper.hold, args=(2.0,))
    try:
        ok, rep, d, (n_beat, gap_beat), (n_tick, gap_tick) = _call_with_heartbeat(client, 3000)
    finally:
        client.close()
    assert ok and rep.data and d >= 1.9
    assert n_beat >= 30 and gap_beat < 0.2   # heartbeat 0.05 s 주기가 끊기지 않는다
    assert n_tick >= 100 and gap_tick < 0.2  # 받기(spin)도 계속 돈다


def test_the_real_gz_binding_holding_the_gil_stays_in_the_helper(monkeypatch):
    import gz_helper
    monkeypatch.setenv("GZ_PARTITION", f"person_gz_test_{os.getpid()}")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    client = gz_helper.GzClient()
    try:  # 없는 서비스: 실제 바인딩이 GIL을 쥔 채 1.5 s를 다 기다린다
        ok, _, d, (n_beat, gap_beat), (n_tick, gap_tick) = _call_with_heartbeat(client, 1500)
    finally:
        client.close()
    assert not ok and d >= 1.4
    assert n_beat >= 20 and gap_beat < 0.2
    assert n_tick >= 70 and gap_tick < 0.2


def test_a_mute_helper_is_replaced_and_the_call_fails():
    import fake_gz_helper
    import gz_helper
    client = gz_helper.GzClient(target=fake_gz_helper.mute)
    try:
        first = client.pid
        ok, _, d, _, (n_tick, _) = _call_with_heartbeat(client, 200)
        assert not ok and d < 6.0 and n_tick > 50
        assert client.pid != first and client.alive()
    finally:
        client.close()


def test_the_helper_knows_every_request_type_it_is_sent(monkeypatch):
    import gz_helper
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_v_pb2 import Pose_V
    monkeypatch.setenv("GZ_PARTITION", f"person_gz_types_{os.getpid()}")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    client = gz_helper.GzClient()
    try:
        first = client.pid
        for req in (EntityFactory(sdf="<sdf/>"), Entity(name="x"), Pose_V()):
            ok, _ = client.request("/world/nope_person_test/x", req, Boolean, 100)
            assert ok is False
        assert client.pid == first and client.alive()  # 타입을 몰라 죽고 다시 뜬 것이 아니다
    finally:
        client.close()


def test_a_dead_helper_is_started_again():
    import fake_gz_helper
    import gz_helper
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    client = gz_helper.GzClient(target=fake_gz_helper.die)
    try:
        first = client.pid
        ok, _ = client.request("/world/x/set_pose_vector", Pose_V(), Boolean, 200)
        assert ok is False and client.pid != first and client.alive()
    finally:
        client.close()


# ---- 칸 사이 양보(yield_point) ----
def _yield_point_src():
    text = (TOOL / "run_person_gz.sh").read_text(encoding="utf-8")
    start = text.index("yield_point() {")
    return "domain_free() { echo domain_checked >> \"$SAYLOG\"; }\n" + text[start:text.index("\n}\n", start) + 3]


@pytest.mark.skipif(sys.platform == "win32", reason="flock은 리눅스(WSL)에서")
def test_yield_point_releases_both_locks_and_takes_them_again(tmp_path):
    """YIELD 파일이 있으면 fd 8 · 9 잠금을 놓고, 파일을 지우면 다시 잡는다. 없으면 아무것도 안 한다."""
    a, b, y, log = tmp_path / "a.lock", tmp_path / "b.lock", tmp_path / "YIELD", tmp_path / "say.log"
    script = (
        f'SAYLOG="{log}"; say() {{ echo "$*" >> "{log}"; }}\n' + _yield_point_src() +
        f'exec 8>>"{a}" 9>>"{b}"; flock 8; flock 9\n'
        f'YIELD_FILE="{y}" YIELD_POLL_S=0.1 yield_point; echo first-done >> "{log}"\n'
        f'touch "{y}"; YIELD_FILE="{y}" YIELD_POLL_S=0.1 yield_point; echo second-done >> "{log}"\n'
        f'sleep 30\n')
    proc = subprocess.Popen(["bash", "-c", script])
    try:
        def free(path):
            return subprocess.run(["flock", "-n", str(path), "true"]).returncode == 0
        import time
        for _ in range(100):
            if log.exists() and "YIELD: locks released" in log.read_text():
                break
            time.sleep(0.05)
        text = log.read_text()
        assert text.startswith("first-done\n")  # 파일이 없으면 놓지 않는다
        assert free(a) and free(b)  # 둘 다 놓았다
        y.unlink()
        for _ in range(100):
            if "second-done" in log.read_text():
                break
            time.sleep(0.05)
        assert "YIELD over: locks taken again" in log.read_text()
        assert not free(a) and not free(b)  # 다시 잡았다
        assert log.read_text().count("domain_checked") == 1  # 돌아온 뒤에만 도메인을 다시 본다
    finally:
        proc.kill()
        proc.wait()


def test_go_sh_hands_the_yield_file_to_the_full_run_only_after_the_smoke_check():
    go = (TOOL / "go.sh").read_text(encoding="utf-8")
    assert go.index("export YIELD_FILE=$CTL/YIELD") > go.index("확인 판 통과")
    run = (TOOL / "run_person_gz.sh").read_text(encoding="utf-8")
    loop = run.index('for line in "${CELLS[@]}"; do\n  read -r cell trials scene leg ctl args')
    assert run.index("  yield_point", loop) < run.index('run_cell "$cell"', loop)


def test_wsl_renders_with_d3d12_and_linux_nvidia_keeps_prime_offload():
    """집 PC(WSL, /dev/dxg)는 GALLIUM_DRIVER=d3d12, 학원 PC(리눅스 NVIDIA)는 그대로 PRIME offload."""
    run = (TOOL / "run_person_gz.sh").read_text(encoding="utf-8")
    block = run[run.index("if [ -e /dev/dxg ]; then"):]
    block = block[:block.index("\nfi\n")]
    wsl, linux = block.split("\nelse")
    assert "export GALLIUM_DRIVER=d3d12" in wsl and "unset __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME" in wsl
    assert "export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia" in linux


def test_yield_comes_before_the_cell_state_checks_and_smoke_never_yields():
    run = (TOOL / "run_person_gz.sh").read_text(encoding="utf-8")
    loop = run.index('for line in "${CELLS[@]}"; do\n  read -r cell trials scene leg ctl args')
    assert run.index("  yield_point", loop) < run.index('[ -e "$OUT/$cell/DONE" ]', loop)
    go = (TOOL / "go.sh").read_text(encoding="utf-8")
    assert go.index("unset YIELD_FILE") < go.index("4a 확인 판")
    assert 'source "$PERSON_ENV" || finish' in go


def test_smoke_runs_the_base_cell_before_p_leave_so_g3_can_be_judged():
    """12-11 19:27 확인 판은 base 없이 돌아 p_leave G3가 'no base'로 두 번 실패해 조기 종료됐다."""
    go = (TOOL / "go.sh").read_text(encoding="utf-8")
    assert 'SMOKE_CELLS="base_nav_rpp p_leave_rpp v_cut_rpp"' in go
    assert "--only $SMOKE_CELLS" in go and '"$SMOKE" "$SMOKE_CELLS"' in go
    ids = [c.id for c in cl.cells()]
    assert cl.base_cell_id("rpp") == "base_nav_rpp"
    assert ids.index("base_nav_rpp") < ids.index("p_leave_rpp")  # --only도 이 차례로 돈다


@pytest.mark.skipif(sys.platform == "win32", reason="flock은 리눅스(WSL)에서")
def test_take_slot_takes_the_first_free_heavy_lock(tmp_path):
    """HEAVY_LOCKS의 칸 가운데 비어 있는 것을 잡는다. 둘 다 차 있으면 하나가 빌 때까지 기다린다."""
    go = (TOOL / "go.sh").read_text(encoding="utf-8")
    start = go.index("take_slot() {")
    src = go[start:go.index("\n}\n", start) + 3]
    s1, s2, log = tmp_path / "s1", tmp_path / "s2", tmp_path / "log"
    holder = subprocess.Popen(["bash", "-c", f'exec 3>>"{s1}"; flock 3; exec 4>>"{s2}"; flock 4; sleep 1; flock -u 4; sleep 30'])
    try:
        import time
        time.sleep(0.3)
        script = (src + f'LOCK_A=none; HEAVY_LOCKS="{s1} {s2}"; SLOT_POLL_S=0.1; take_slot; echo "$LOCK_A" > "{log}"; sleep 30\n')
        taker = subprocess.Popen(["bash", "-c", script])
        try:
            for _ in range(100):
                if log.exists() and log.read_text().strip():
                    break
                time.sleep(0.05)
            assert log.read_text().strip() == str(s2)  # 칸 1은 아직 차 있고 칸 2가 먼저 비었다
            assert subprocess.run(["flock", "-n", str(s2), "true"]).returncode != 0  # 잡고 있다
        finally:
            taker.kill(); taker.wait()
    finally:
        holder.kill(); holder.wait()
