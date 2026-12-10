"""lattice_mppi 도구 시험(ROS 없이): 장면(4차 판정 장면 + MPPI A3f), 판 전 확인(S자 · 카트 남쪽), 기록만 하는 값
(shim 들어간 횟수 · 진열대 모서리까지 몸 최소 거리), MPPI가 돈 판만 유효, 장면 판정 끝 코드, 사슬 멈추는 규칙.
가짜 기록은 4차 시험(../lattice_gz4/test_gz_tools.py)의 rec_for를 쓴다. 이 폴더 모듈은 4차 모듈과 이름이 겹치지
않게 다른 이름으로 불러온다."""
import importlib.util
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
GZ4 = HERE.parent / "lattice_gz4"
ROOT = HERE.parents[2]


def _load(name, path):
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


ms = _load("mppi_make_scenes", HERE / "make_scenes.py")
su = _load("mppi_summary", HERE / "mppi_summary.py")
pc = _load("mppi_plan_check", HERE / "plan_check.py")
sys.path.insert(0, str(GZ4))
import test_gz_tools as t4  # noqa: E402

A3F = "FollowPathMPPI_G_settle_A3_e_f"


# ---- 장면 ----
def test_scenes_are_the_fourth_stage_judged_scenes_with_only_the_controller_changed():
    import yaml
    scenes = ms.build()
    assert tuple(scenes) == su.SCENES == ("me_q2", "e3q2_cart_side", "oo_oi", "oi_me")
    for name, data in scenes.items():
        old = yaml.safe_load((GZ4 / "scenes" / f"{name}.yaml").read_text(encoding="utf-8"))
        assert data["controllers"] == [A3F] and old["controllers"] == ["FollowPathGoal"]
        assert {k: v for k, v in data.items() if k != "controllers"} == \
            {k: v for k, v in old.items() if k != "controllers"}
        assert data["repeats"] == 5


def test_written_scene_files_match_the_generator():
    import yaml
    for name, data in ms.build().items():
        assert yaml.safe_load((HERE / "scenes" / f"{name}.yaml").read_text(encoding="utf-8")) == data


def test_the_a3f_block_is_the_one_from_102fa341_and_adds_only_the_two_settings_to_a3e():
    path = "sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml"
    old = subprocess.run(["git", "-C", str(ROOT), "show", f"102fa341:{path}"], capture_output=True,
                         text=True, check=True).stdout
    assert (ROOT / path).read_text(encoding="utf-8") == old
    import yaml
    ctl = yaml.safe_load(old)["controller_server"]["ros__parameters"]
    e, f = ctl["FollowPathMPPI_G_settle_A3_e"], ctl[A3F]
    assert {k for k in f if f[k] != e.get(k)} == {"max_angular_accel"}
    assert f["max_angular_accel"] == 3.2 and f["angular_dist_threshold"] == 0.25
    assert f["angular_disengage_threshold"] == e["angular_disengage_threshold"] == 0.2


# ---- 판 전 확인 ----
def ref_me_q2():
    return pc.ref4("me_q2")


def test_s_curve_accepts_every_fourth_stage_first_plan_and_rejects_a_straight_or_reversed_plan():
    refs = ref_me_q2()
    assert len(refs) == 5
    for plan in refs:
        assert pc.s_curve(plan, 1.645, 1.66)[0]
    straight = [[1.645, 0.55 - 0.04 * i] for i in range(11)]
    assert not pc.s_curve(straight, 1.645, 1.66)[0]
    west_then_east = [[1.645, 0.55], [1.59, 0.45], [1.70, 0.30], [1.66, 0.15]]
    assert not pc.s_curve(west_then_east, 1.645, 1.66)[0]
    assert not pc.s_curve([], 1.645, 1.66)[0]


def write_checks(folder, me_q2=None, e3q2=None):
    folder.mkdir(parents=True, exist_ok=True)
    plans = {"me_q2": ref_me_q2()[0] if me_q2 is None else me_q2,
             "e3q2_cart_side": t4.PASS_PLAN if e3q2 is None else e3q2}
    for scene, pts in plans.items():
        (folder / f"{scene}.path.json").write_text(json.dumps({"scene": scene, "error_code": 0, "points": pts}))


def test_plan_judge_needs_the_s_curve_and_the_south_pass(tmp_path, capsys):
    write_checks(tmp_path / "a")
    assert pc.judge(tmp_path / "a") == 0
    assert "4차 첫 계획과 거리 0.000 m" in capsys.readouterr().out
    write_checks(tmp_path / "b", e3q2=t4.DETOUR_PLAN)
    assert pc.judge(tmp_path / "b") == 1
    write_checks(tmp_path / "c", me_q2=[[1.645, 0.55], [1.66, 0.15]])
    assert pc.judge(tmp_path / "c") == 1
    (tmp_path / "d").mkdir()
    assert pc.judge(tmp_path / "d") == 1


# ---- 기록만 하는 값 · 유효한 판 ----
def rec_for(scene="oi_me", mppi=True, **kw):
    rec = t4.rec_for(scene, **kw)
    rec["controller"] = A3F
    rec["compute"] = [[c[0], A3F, 5.0] for c in rec["cmd"]] if mppi else []
    rec["kept"] = []
    return rec


def row(scene="oi_me", **kw):
    cfg = su.load_cfg(scene)
    return su.run_row(rec_for(scene, **kw), cfg, su.mt.footprint(), su.mt.arena_rects(), su.shelf_corners(),
                      su.ref4_plans(scene))


def test_a_clean_mppi_run_is_valid_and_passes():
    r = row()
    assert r["valid"] and r["mppi_ran"] and r["fails"] == []
    assert r["shim_n"] == 0


def test_a_run_where_mppi_did_not_compute_or_another_controller_ran_is_invalid():
    assert not row(mppi=False)["valid"]
    cfg = su.load_cfg("oi_me")
    rec = rec_for()
    rec["controller"] = "FollowPathGoal"
    assert not su.run_row(rec, cfg, su.mt.footprint(), su.mt.arena_rects(), su.shelf_corners(), [])["valid"]


def test_shim_count_counts_rotation_pieces_without_an_mppi_call():
    rec = rec_for()
    t1 = rec["t_end"]
    rec["compute"] = [[t, A3F, 5.0] for t in (0.0, 0.05, 0.10)]
    rec["cmd"] = ([[0.2 + 0.05 * k, 0.0, 0.8] for k in range(6)]          # 조각 1
                  + [[1.0, 0.1, 0.0]]
                  + [[2.0 + 0.05 * k, 0.0, -0.8] for k in range(4)]       # 조각 2
                  + [[t1, 0.0, 0.0]])
    assert su.shim_count(rec) == 2
    rec["compute"] = []
    assert su.shim_count(rec) is None


def test_corner_min_matches_a_full_search_and_is_zero_with_a_corner_inside_the_body():
    body, corners = su.mt.footprint(), su.shelf_corners()
    rec = rec_for("me_q2")
    d, c = su.corner_min(rec, body, corners)
    full = min((su.mv.poly_dist(su.mv.to_world(body, x, y, yaw), [k]), k)
               for _, x, y, yaw in su.mt.within(rec["truth"], rec["t_start"], rec["t_end"]) for k in corners)
    assert d == pytest.approx(full[0]) and c == full[1]
    corner = (1.574, 0.364)
    assert corner in corners
    rec["truth"] = [[0.0, corner[0], corner[1], 0.0], [rec["t_end"], corner[0], corner[1], 0.0]]
    assert su.corner_min(rec, body, corners) == (0.0, corner)


def test_first_plan_distance_to_the_fourth_stage_is_recorded_only_for_me_q2():
    rec = rec_for("me_q2")
    rec["plans"] = [[0.0, ref_me_q2()[2]]]
    r = su.run_row(rec, su.load_cfg("me_q2"), su.mt.footprint(), su.mt.arena_rects(), su.shelf_corners(),
                   su.ref4_plans("me_q2"))
    assert r["plan_vs4_m"] == 0.0
    assert row("oi_me")["plan_vs4_m"] is None


# ---- 장면 판정 끝 코드 ----
def write_cell(out, scene, n=5, done=True, stall=0.0, mppi=True):
    legs = out / f"{scene}__{su.VAR}" / "legs"
    legs.mkdir(parents=True)
    for i in range(n):
        rec = rec_for(scene, stall_s=stall if i == 1 else 0.0, mppi=mppi)
        rec["repeat"] = i
        (legs / f"{scene}_{A3F}_{i}.json").write_text(json.dumps(rec))
    if done:
        (legs.parent / "done").touch()


@pytest.mark.parametrize("kw, code", [({}, 0), ({"stall": 12.0}, 1), ({"n": 4}, 2), ({"done": False}, 2),
                                      ({"mppi": False}, 2)])
def test_cell_exit_code_is_0_pass_1_fail_2_undecided(tmp_path, kw, code):
    write_cell(tmp_path, "oi_me", **kw)
    assert su.main([str(tmp_path), "--cell", "oi_me"]) == code


def test_overall_fails_on_any_failure_and_passes_only_with_four_passes():
    assert su.overall({"me_q2": "통과", "e3q2_cart_side": "실패"}) == "실패"
    assert su.overall({"me_q2": "통과"}) == "판정 불가"
    assert su.overall({s: "통과" for s in su.SCENES}) == "통과"


# ---- 사슬 ----
STUB = """#!/usr/bin/env bash
out=$1; scene=$2
n=$(cat "$BROKEN_FILE" 2>/dev/null || echo 0)
echo "$scene|$BENCH_LAUNCH_ARGS|$BENCH_OVERRIDES|${BENCH_LIDAR_NOISE-unset}|${BENCH_REPEATS-unset}|${BENCH_CONTROLLERS-unset}" >> "$ARGS_FILE"
if [ "$n" -gt 0 ]; then echo $((n - 1)) > "$BROKEN_FILE"; echo "bench: Nav2 did not come up"; exit 1; fi
mkdir -p "$out/legs"
python3 "$WRITE_RECS" "$scene" "$out/legs"
echo "bench $scene: 5/5 repeats, 0 resets"
"""
WRITER = """import json, os, sys
sys.path.insert(0, %r)
import test_tools as t
scene, legs = sys.argv[1], sys.argv[2]
stall = float(os.environ.get("STALL_" + scene, "0"))
for i in range(5):
    rec = t.rec_for(scene, stall_s=stall if i == 1 else 0.0, mppi=os.environ.get("NO_MPPI") != "1")
    rec["repeat"] = i
    open(f"{legs}/{scene}_{t.A3F}_{i}.json", "w").write(json.dumps(rec))
"""


def chain(tmp_path, broken=0, checks=True, **extra):
    if checks:
        write_checks(tmp_path / "out" / "plan_check", **(checks if isinstance(checks, dict) else {}))
    stub, writer = tmp_path / "stub.sh", tmp_path / "write.py"
    stub.write_text(STUB)
    writer.write_text(WRITER % str(HERE))
    (tmp_path / "broken").write_text(str(broken))
    env = dict(os.environ, RUN_BENCH=str(stub), WRITE_RECS=str(writer), GZ_CHECK_INSTALL="0",
               BROKEN_FILE=str(tmp_path / "broken"), ARGS_FILE=str(tmp_path / "args"),
               LOCK_A=str(tmp_path / "a.lock"), LOCK_B=str(tmp_path / "b.lock"), MIN_START_MB="0",
               GZ_INSTALL=str(tmp_path))
    env.update(extra)
    (tmp_path / "setup.bash").write_text("")
    out = tmp_path / "out"
    rc = subprocess.run(["bash", str(HERE / "run_gz.sh"), str(out)], env=env, capture_output=True,
                        text=True, timeout=600).returncode
    args = tmp_path / "args"
    lines = [ln.split("|") for ln in args.read_text().splitlines()] if args.exists() else []
    return rc, out, lines


PLANNER = ("global_planner:=lattice global_footprint:=poly global_footprint_padding:=0.01"
           " lattice_analytic_expansion:=false lattice_primitives:=r005 plan_keep_log_level:=info")
SIM = ("mppi_auto:=false cmd_response:=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"
       " sim_angular_accel:=20 sim_odom_hz:=30")


def test_chain_runs_the_four_scenes_in_the_user_order_with_the_fourth_planner_and_the_a3f_block(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, lines = chain(tmp_path)
    assert rc == 0
    assert [ln[0] for ln in lines] == ["me_q2", "e3q2_cart_side", "oo_oi", "oi_me"]
    for _, args, ovr, noise, repeats, ctls in lines:
        assert args == f"{PLANNER} {SIM}"
        assert ovr == str(ROOT / "sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml")
        assert (noise, repeats, ctls) == ("0.003", "unset", "unset")
    assert "실험 판정: **통과**" in (out / "summary.md").read_text()
    assert not (out / "STOPPED").exists()


def test_bench_settings_from_the_caller_environment_do_not_reach_the_runs(tmp_path):
    rc, _, lines = chain(tmp_path, STALL_me_q2="12", BENCH_LIDAR_NOISE="0.02", BENCH_REPEATS="2",
                         BENCH_CONTROLLERS="FollowPathGoal")
    assert rc == 4 and [ln[3:] for ln in lines] == [["0.003", "unset", "unset"]]


def test_a_failed_first_scene_stops_the_chain_and_closes_the_lattice(tmp_path):
    rc, out, lines = chain(tmp_path, STALL_me_q2="12")
    assert rc == 4 and [ln[0] for ln in lines] == ["me_q2"]
    assert "라티스를 닫는다" in (out / "STOPPED").read_text()
    assert (out / f"me_q2__{su.VAR}" / "done").exists()
    assert "실험 판정: **실패**" in (out / "summary.md").read_text()


def test_a_failed_second_scene_stops_before_the_third(tmp_path):
    rc, out, lines = chain(tmp_path, STALL_e3q2_cart_side="12")
    assert rc == 4 and [ln[0] for ln in lines] == ["me_q2", "e3q2_cart_side"]


def test_an_undecided_scene_also_stops_the_chain_without_the_closing_words(tmp_path):
    rc, out, lines = chain(tmp_path, NO_MPPI="1")
    assert rc == 4 and len(lines) == 1
    text = (out / "STOPPED").read_text()
    assert "통과 아님" in text and "라티스를 닫는다" not in text


def test_no_launch_without_a_passed_plan_check(tmp_path):
    rc, _, lines = chain(tmp_path, checks={"me_q2": [[1.645, 0.55], [1.66, 0.15]]})
    assert rc == 7 and lines == []
    (tmp_path / "x").mkdir()
    rc, _, lines = chain(tmp_path / "x", checks=False)
    assert rc == 7 and lines == []


def test_one_broken_launch_is_retried_and_a_stopped_folder_is_refused(tmp_path):
    rc, out, lines = chain(tmp_path, broken=1, STALL_me_q2="12")
    assert rc == 4 and [ln[0] for ln in lines] == ["me_q2", "me_q2"]
    assert (out / f"me_q2__{su.VAR}.try1").is_dir()
    rc, _, lines2 = chain(tmp_path)
    assert rc == 6 and len(lines2) == len(lines)


def test_the_scripts_parse():
    for name in ("run_gz.sh", "plan_check.sh", "go.sh", "records.sh"):
        assert subprocess.run(["bash", "-n", str(HERE / name)]).returncode == 0
