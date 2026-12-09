"""MPPI G 칸 판 도구(지표 · 판정 · 끝 조건 · 장면 · 실행기 함수)를 가짜 입력으로 시험한다(Gazebo · ROS 없이).

    python3 -m pytest results/2026-12-09/mppi_g_fleet/scripts -q
"""
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
if str(REPO / "pc" / "fleet_core") not in sys.path:
    sys.path.append(str(REPO / "pc" / "fleet_core"))
import end_watch  # noqa: E402
import g_metrics as gm  # noqa: E402
import judge  # noqa: E402
import scenes  # noqa: E402

BASH = shutil.which("bash") or "bash"
SQUARE = ((0.05, 0.05), (-0.05, 0.05), (-0.05, -0.05), (0.05, -0.05))  # 시험용 0.1 m 정사각 발자국
PARAMS = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_params.yaml"


def straight(t0, t1, p0, p1, yaw=0.0, hz=20.0):
    n = int(round((t1 - t0) * hz))
    return [(t0 + (t1 - t0) * i / n, p0[0] + (p1[0] - p0[0]) * i / n,
             p0[1] + (p1[1] - p0[1]) * i / n, yaw) for i in range(n + 1)]


def still(t0, t1, p, hz=20.0):
    return straight(t0, t1, p, p, hz=hz)


def far_truth(t1, scene="fleet8"):
    """로봇들이 서로 멀리 서 있는 참 자세."""
    robots = scenes.SCENES[scene].robots
    return {r: still(0, t1, (0.3 + 0.6 * i, 0.5)) for i, r in enumerate(robots)}


def facts(truth, states=None, events=(), run="fleet8_g_1", solid=lambda x, y, yaw: 1.0, **kw):
    first = scenes.SCENES[run.split("_")[0]].robots[0]
    pairs = [(t, t) for t, *_ in truth.get(first, [])]
    return gm.facts_of(run, truth, states or {}, list(events), pairs, solid=solid, fp=SQUARE, **kw)


def moving(t0, t1, goal="O_X", hz=5.0, state="MOVING"):
    n = int(round((t1 - t0) * hz))
    return [(t0 + i / hz, state, goal) for i in range(n)]


# ---- 10 s 멈춤 ----
def test_stall_of_ten_seconds_while_moving_counts_and_records_place_and_goal():
    truth = far_truth(40)
    # 0.4 m/s로 와서 서고 떠난다(고정점은 반경 0.05 m 안에 처음 든 자세라 앞뒤로 0.125 s씩 늘 수 있다)
    truth["pode1"] = straight(0, 5, (-1.5, 0.5), (0.5, 0.5)) + still(5, 15, (0.5, 0.5))[1:] \
        + straight(15, 16, (0.5, 0.5), (0.9, 0.5))[1:]
    st = {"pode1": moving(0, 20) + [(20.0, "IDLE", "")], "pode2": [(0.0, "IDLE", "")]}
    f = facts(truth, st)
    assert f["stalls_10s"] == 1
    (s,) = f["stalls"]
    assert s["robot"] == "pode1" and s["start"] == pytest.approx(5.0, abs=0.15)
    assert s["length"] >= 10.0 and s["x"] == pytest.approx(0.5, abs=0.05) and s["y"] == 0.5 and s["goal"] == "O_X"


def test_stall_just_under_ten_seconds_does_not_count():
    truth = far_truth(40)
    truth["pode1"] = straight(0, 5, (-1.5, 0.5), (0.5, 0.5)) + still(5, 14.7, (0.5, 0.5))[1:] \
        + straight(14.7, 15.7, (0.5, 0.5), (0.9, 0.5))[1:]
    st = {"pode1": moving(0, 20), "pode2": [(0.0, "IDLE", "")]}
    assert facts(truth, st)["stalls_10s"] == 0


def test_creep_inside_five_cm_is_a_stall_and_leaving_re_anchors():
    # 12 s 동안 0.04 m 기어감(반경 안) -> 멈춤, 그 뒤 0.2 m를 12 s에 감(반경을 벗어나며 고정점이 바뀜) -> 멈춤 아님
    truth = far_truth(40)
    truth["pode1"] = straight(0, 12, (0.5, 0.5), (0.54, 0.5)) + straight(12, 24, (0.54, 0.5), (0.74, 0.5))[1:]
    st = {"pode1": moving(0, 24), "pode2": [(0.0, "IDLE", "")]}
    f = facts(truth, st)
    assert f["stalls_10s"] == 1 and f["stalls"][0]["start"] == 0.0


def test_non_moving_state_breaks_the_span():
    # 서 있는 20 s 가운데 10 s에 WAITING 표본 하나 -> 두 구간(각 10 s 밑)
    truth = far_truth(40)
    truth["pode1"] = still(0, 20, (0.5, 0.5))
    st = {"pode1": moving(0, 9.8) + [(9.8, "WAITING", "")] + moving(10.0, 19.0) + [(19.0, "IDLE", "")],
          "pode2": [(0.0, "IDLE", "")]}
    assert facts(truth, st)["stalls_10s"] == 0
    st["pode1"] = moving(0, 20)
    assert facts(truth, st)["stalls_10s"] == 1


def test_blocked_and_recovering_count_as_stalls_too_and_are_also_recorded_apart():
    # 기준 4절 J4(12-09 판 전 조임): MOVING · BLOCKED · RECOVERING 동안 머문 10 s는 모두 멈춤
    truth = far_truth(40)
    truth["pode1"] = still(0, 30, (0.5, 0.5))
    st = {"pode1": moving(0, 12, state="BLOCKED") + moving(12, 30, state="IDLE"), "pode2": [(0.0, "IDLE", "")]}
    f = facts(truth, st)
    assert f["stalls_10s"] == 1 and f["blocked_10s"] == 1
    # WAITING(관제가 세움) · IDLE에서 머문 것은 세지 않는다
    st["pode1"] = moving(0, 12, state="WAITING") + moving(12, 30, state="IDLE")
    f = facts(truth, st)
    assert f["stalls_10s"] == 0 and f["blocked_10s"] == 0
    st["pode1"] = moving(0, 6, state="BLOCKED") + moving(6, 13, state="RECOVERING") + [(13.0, "IDLE", "")]
    assert facts(truth, st)["blocked_10s"] == 1  # BLOCKED와 RECOVERING은 한 구간


def test_stalls_unknown_without_states_and_cleaner_is_not_counted():
    truth = far_truth(40)
    assert facts(truth, {"pode1": moving(0, 30)})["stalls_10s"] is None  # pode2 상태 없음
    st = {"pode1": [(0.0, "IDLE", "")], "pode2": [(0.0, "IDLE", "")], "pode3": moving(0, 30)}
    assert facts(truth, st)["stalls_10s"] == 0  # 청소 로봇 pode3은 세지 않음


def test_d2_counts_all_three_transports():
    truth = far_truth(40, "d2")
    st = {r: moving(0, 30) for r in ("pode1", "pode2", "pode3")}
    f = facts(truth, st, run="d2_g_1")
    assert f["stalls_10s"] == 3 and {s["robot"] for s in f["stalls"]} == {"pode1", "pode2", "pode3"}
    assert "coverage_truth" not in f and "lap_time" not in f  # 청소 지표는 d2에서 타지 않는다


# ---- 접촉 · 몸 틈 ----
def test_body_gap_and_contacts_between_robots():
    truth = far_truth(20)
    truth["pode1"] = straight(0, 10, (1.2, 0.8), (0.998, 0.5)) + straight(10, 20, (0.998, 0.5), (1.3, 0.5))[1:]
    truth["pode2"] = still(0, 20, (0.9, 0.5))
    f = facts(truth)
    assert f["pair_min_gap"]["pode1-pode2"] == 0.0 and f["pair_contacts"]["pode1-pode2"] == 1
    assert f["contacts"] == 1 and f["min_body_gap"] == 0.0


def test_contacts_include_walls_and_are_unknown_without_truth_or_solid():
    truth = far_truth(20)
    f = facts(truth, solid=lambda x, y, yaw: 0.0 if x < 0.5 else 1.0)  # pode1(x 0.3)만 벽에 닿음
    assert f["solid_contacts"]["pode1"] == 1 and f["contacts"] == 1
    assert f["solid_min_gap"]["pode2"] == 1.0
    del truth["pode3"]
    f = facts(truth)
    assert f["contacts"] is None and f["min_body_gap"] is None
    assert facts(far_truth(20), solid=None)["contacts"] is None


def test_solid_gap_v7_walls_and_shelves():
    gap = gm.solid_gap_fn("v7")
    # 몸 뒤 끝 −0.076 m: x 0.086이면 서쪽 벽과 0.01 m
    assert gap(0.086, 0.5, 0.0) == pytest.approx(0.010, abs=1e-6)
    assert gap(0.05, 0.5, 0.0) == 0.0
    # 남쪽 진열대 (0.704, 0.364)-(1.014, 0.404) 바로 아래, 몸 옆(0.056)과 0.02 m
    assert gap(0.85, 0.364 - 0.056 - 0.02, 0.0) == pytest.approx(0.02, abs=1e-6)


def test_solid_gap_d2_reads_the_d2_layout():
    v7, d2 = gm.solid_gap_fn("v7"), gm.solid_gap_fn("d2")
    # d2 진열대 (0.50, 0.775)-(1.48, 0.79) 바로 위 0.02 m(급행 띠). v7이면 진열대 A 윗면 0.794에서 0.016 m
    y = 0.79 + 0.056 + 0.02
    assert d2(1.0, y, 0.0) == pytest.approx(0.02, abs=1e-6)
    assert v7(1.0, y, 0.0) == pytest.approx(0.016, abs=1e-6)
    # d2 북쪽 벽 0.99(v7은 0.98)
    assert d2(1.0, 0.99 - 0.056 - 0.01, 0.0) == pytest.approx(0.01, abs=1e-6)
    # d2 진열대 아래쪽(0.775)
    assert d2(1.0, 0.775 - 0.056 - 0.03, 0.0) == pytest.approx(0.03, abs=1e-6)


def test_d2_sim_world_shelf_matches_the_map():
    import re
    sdf = (REPO / "sim" / "fleet_gz_sim" / "worlds" / "arena_d2.sdf").read_text(encoding="utf-8")
    m = re.search(r'collision name="shelf_1"><pose>([\d.]+) ([\d.]+) [\d.]+ 0 0 0</pose><geometry><box>'
                  r'<size>([\d.]+) ([\d.]+)', sdf)
    cx, cy, sx, sy = map(float, m.groups())
    from fleet_core.fleet_map import load_fleet_map
    (x0, y0, x1, y1), = load_fleet_map("d2").sim_shelves
    assert (cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2) == pytest.approx((x0, y0, x1, y1), abs=1e-6)


# ---- 출고 · 끝 · 버림 ----
def test_shipped_and_ship_end():
    ev = [(100.0, "ORDER_SHIPPED", "central", "O-001"), (250.0, "ORDER_SHIPPED", "central", "O-002"),
          (50.0, "ORDER_ACCEPTED", "central", "")]
    f = facts(far_truth(300), events=ev)
    assert f["shipped"] == 2 and f["ship_end_t"] == 250.0


def test_end_due_fleet8_needs_laps_end_and_eight_shipped():
    s = scenes.SCENES["fleet8"]
    assert end_watch.end_due(s, 100.0, 110.0, 8, 112.9) is None
    assert end_watch.end_due(s, 100.0, 110.0, 8, 113.0) == "laps_end"
    assert end_watch.end_due(s, None, 110.0, 8, 500.0) is None  # 바퀴 끝 없음
    assert end_watch.end_due(s, 100.0, None, 7, 500.0) is None  # 출고 모자람
    assert end_watch.end_due(s, None, None, 0, 900.0) == "limit"
    assert end_watch.end_due(s, None, None, 0, 899.9) is None


def test_end_due_d2_ends_on_shipped_alone_with_a_longer_limit():
    s = scenes.SCENES["d2"]
    assert end_watch.end_due(s, None, 400.0, 8, 403.0) == "shipped"
    assert end_watch.end_due(s, None, 400.0, 8, 402.9) is None
    assert end_watch.end_due(s, None, None, 7, 900.0) is None
    assert end_watch.end_due(s, None, None, 7, 1800.0) == "limit"
    assert "CLEAN_LAPS_END" not in " ".join(end_watch.plan("d2_g_1"))
    assert "CLEAN_LAPS_END" in " ".join(end_watch.plan("fleet8_rpp_1"))


G_RAN = {r: {"FollowPathMPPI_G": 5, "delay_comp_settle": 1, "timing FollowPathMPPI_G": 4}
         for r in ("pode1", "pode2")}


def test_discard_and_check_codes():
    ok = {"rtf": 0.985, "end_why": "shipped", "memstop": False, "cell": "g", "contacts": 0,
          "scene": "fleet8", "mppi_log": G_RAN, "stalls_10s": 0, **P_G}
    assert gm.discard(ok) == [] and gm.check_code(ok) == 0
    for why in ("laps_end", "limit"):
        assert gm.discard({**ok, "end_why": why}) == []
    assert gm.discard({**ok, "rtf": 0.975}) and gm.discard({**ok, "rtf": None})
    assert gm.discard({**ok, "end_why": "interrupted"}) and gm.discard({**ok, "end_why": None})
    assert gm.check_code({**ok, "memstop": True}) == 3
    assert gm.check_code({**ok, "contacts": 1}) == 4  # g 칸 접촉 -> 조기 종료
    no_g = {r: {"FollowPathMPPI_G": 0, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0} for r in G_RAN}
    assert gm.check_code({**ok, "contacts": 1, "cell": "rpp", "mppi_log": no_g, **P_RPP}) == 0
    assert gm.check_code({**ok, "contacts": None}) == 0
    assert gm.check_code({**ok, "contacts": 1, "rtf": 0.5}) == 4  # g 칸 접촉은 버릴 판이어도 멈춘다(12-09 조임)


def test_count_log_attributes_lines_to_robots():
    text = ("[component_container_isolated-5] [INFO] [1.0] [pode1.controller_server]: Created controller : "
            "FollowPathMPPI_G of type nav2_mppi_controller::MPPIController\n"
            "[INFO] [launch_ros]: Loaded node '/pode2/controller_server' FollowPathMPPI_G\n"
            "[x] [pode1.controller_server]: delay_comp_settle on\n"
            "[x] [pode11.controller_server]: FollowPathMPPI_G\n"
            "no robot FollowPathMPPI_G\n")
    c = gm.count_log(text, ("pode1", "pode2"))
    assert c == {"pode1": {"FollowPathMPPI_G": 1, "delay_comp_settle": 1, "timing FollowPathMPPI_G": 0},
                 "pode2": {"FollowPathMPPI_G": 1, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0}}


def test_summary_rows_and_group_values():
    a = facts(far_truth(20), run="fleet8_g_1")
    b = facts(far_truth(20), run="fleet8_g_2")
    md = gm.summary_md([a, b], [("fleet8_g_3", ["real-time factor 0.5 < 0.9"])])
    assert md.count("| fleet8_g_") == 2 and "버린 판: fleet8_g_3" in md
    assert "| fleet8 | g | 2 | 0 |" in md


# ---- 판정 ----
def row(run, contacts=0, gap=0.08, shipped=8, stalls=0, build="ws", code="abc", g_lines=None):
    scene, cell, _ = scenes.parse_run(run)
    n = (3 if cell == "g" else 0) if g_lines is None else g_lines
    log = {r: {"FollowPathMPPI_G": n, "delay_comp_settle": 0, "timing FollowPathMPPI_G": n}
           for r in scenes.SCENES[scene].transports}
    robots = scenes.SCENES[scene].robots
    plugins = "['FollowPath', 'FollowPathMPPI'" + (", 'FollowPathMPPI_G']" if cell == "g" else "]")
    params = {"param_plugins": {r: "String values are: " + plugins for r in robots},
              "param_settle": ({r: "Boolean value is: True" for r in scenes.SCENES[scene].transports}
                               if cell == "g" else {})}
    return {"run": run, "scene": scene, "cell": cell, "contacts": contacts, "min_body_gap": gap,
            "shipped": shipped, "stalls_10s": stalls, "build": build, "code": code, "mppi_log": log, **params}


def full(scene="fleet8", g=None, rpp=None):
    g = g or {}
    rpp = rpp or {}
    return ([row(f"{scene}_g_{i}", **g) for i in range(1, 6)]
            + [row(f"{scene}_rpp_{i}", **rpp) for i in range(1, 6)])


def verdict(rows, scene="fleet8"):
    return judge.judge(scene, rows, [])


def test_judge_passes_when_all_four_hold_and_equal_gap_passes():
    v, items = verdict(full(g={"gap": 0.07}, rpp={"gap": 0.07}))
    assert v == "합격" and set(items.values()) == {"통과"}


def test_judge_fails_on_smaller_gap_fewer_shipped_or_a_stall():
    assert verdict(full(g={"gap": 0.0699}, rpp={"gap": 0.07}))[1]["J2"] == "불합격"
    v, items = verdict(full(g={"shipped": 7}))
    assert v == "불합격" and items["J3"] == "불합격"
    v, items = verdict(full(g={"stalls": 1}, rpp={"stalls": 3}))
    assert v == "불합격" and items["J4"] == "불합격"


def test_judge_unknown_contact_is_unknown():
    rows = full()
    rows[0]["contacts"] = None
    v, items = verdict(rows)
    assert v == "판정 못 함" and items["J1"] == "판정 못 함"


def test_judge_contact_in_g_fails_even_with_too_few_runs():
    rows = [row("fleet8_g_1"), row("fleet8_rpp_1"), row("fleet8_rpp_2"), row("fleet8_g_2", contacts=1)]
    v, items = verdict(rows)
    assert v == "불합격" and items == {"J1": "불합격"}


def test_judge_too_few_runs_is_unknown_and_rpp_contacts_do_not_fail():
    rows = full()[:-1]
    assert verdict(rows)[0] == "판정 못 함"
    assert verdict(full(rpp={"contacts": 2}))[0] == "합격"


def test_judge_mixed_builds_is_unknown():
    rows = full()
    rows[-1]["build"] = "other"
    assert verdict(rows)[0] == "판정 못 함"


def test_judge_reads_jsonl_and_skips_discarded_and_other_scenes(tmp_path):
    p = tmp_path / "s.jsonl"
    lines = [{"facts": r, "discard": []} for r in full()]
    lines += [{"facts": row("fleet8_g_6", contacts=3), "discard": ["real-time factor 0.5 < 0.9"]},
              {"facts": row("d2_g_1", contacts=3), "discard": []}]
    p.write_text("".join(json.dumps(x) + "\n" for x in lines), encoding="utf-8")
    rows, extra = judge.load_rows([p], "fleet8")
    assert len(rows) == 10 and verdict(rows)[0] == "합격"
    # 버린 g 칸 판의 접촉은 따로 돌려주고, 판정에 넣으면 불합격(기준 5절, 12-09 조임)
    assert [r["run"] for r in extra] == ["fleet8_g_6"]
    assert judge.judge("fleet8", rows, [], extra)[0] == judge.FAIL


# ---- 장면 · 칸 ----
def test_parse_run_and_launch_args():
    assert scenes.parse_run("fleet8_g_3") == ("fleet8", "g", 3)
    assert scenes.parse_run("d2_rpp_12") == ("d2", "rpp", 12)
    for bad in ("fleet8_g", "nope_g_1", "fleet8_baseline_1", "fleet8_g_x", "fleet8_g_1_2"):
        with pytest.raises(KeyError):
            scenes.parse_run(bad)
    g8, r8 = scenes.launch_args("fleet8", "g"), scenes.launch_args("fleet8", "rpp")
    assert "mppi_g_robots:=pode1 pode2" in g8 and "mppi_g_settle:=true" in g8
    assert not any(a.startswith("mppi_g") for a in r8)
    assert r8 == ["layout:=v7", "monitor:=false", "sim_dock_stub:=true", "cleaners:=pode3",
                  "cleaner_follow_wall:=true", "gui:=false", "rviz:=none", "fleet_record:=true", "scenario:=gz_v7"]
    gd2 = scenes.launch_args("d2", "g")
    assert "mppi_g_robots:=pode1 pode2 pode3" in gd2 and "layout:=d2" in gd2 and "scenario:=gz_d2" in gd2
    assert not any(a.startswith("cleaner") for a in gd2)


def test_scene_params_only_change_existing_keys_and_load():
    from fleet_core.common.params import load_params
    import yaml
    base = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    for name, scene in scenes.SCENES.items():
        assert set(scene.params) <= set(base)
        data = {**base, **{k: yaml.safe_load(v) for k, v in scene.params.items()}}
        tmp = HERE / f"_tmp_{name}.yaml"
        tmp.write_text(yaml.safe_dump(data), encoding="utf-8")
        try:
            load_params(tmp)
        finally:
            tmp.unlink()
    assert scenes.SCENES["fleet8"].params == {"clean_max_laps": "1"} and scenes.SCENES["d2"].params == {}


# ---- run_g.sh (Gazebo · ROS 없이 함수만) ----
def bash_lib(script, tmp_path):
    # 판 앞 부하 관문은 시험에서 끈다(PC 부하와 무관하게, 관문 시험은 스스로 LOAD_MAX를 준다)
    cmd = f"export PY='{sys.executable}' RUN_G_LIB=1 LOAD_MAX=1000000; source '{HERE / 'run_g.sh'}'; {script}"
    return subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, cwd=tmp_path)


def test_run_g_syntax():
    for f in ("run_g.sh", "gz_guard_native.sh", "test_gz_guard_native.sh"):
        r = subprocess.run([BASH, "-n", str(HERE / f)], capture_output=True, text=True)
        assert r.returncode == 0, f + r.stderr


def test_expand_names_short_and_full_and_refuses_other_scenes(tmp_path):
    r = bash_lib("expand_names fleet8 g1 rpp1 rpp12 fleet8_g_2", tmp_path)
    assert r.returncode == 0, r.stderr
    assert r.stdout.split() == ["fleet8_g_1", "fleet8_rpp_1", "fleet8_rpp_12", "fleet8_g_2"]
    assert bash_lib("expand_names fleet8 d2_g_1", tmp_path).returncode != 0
    assert bash_lib("expand_names d2 base1", tmp_path).returncode != 0


def test_launch_argv_keeps_the_robot_list_as_one_argument(tmp_path):
    # 배열로 받아 인자 수와 인자 하나하나를 본다(ros2 launch에 넘기는 꼴 그대로)
    r = bash_lib('mapfile -t a < <(launch_argv fleet8 g); echo "${#a[@]}"; printf "<%s>\\n" "${a[@]}"', tmp_path)
    out = r.stdout.splitlines()
    assert out[0] == str(len(scenes.launch_args("fleet8", "g")))
    assert "<mppi_g_robots:=pode1 pode2>" in out and "<mppi_g_settle:=true>" in out
    r = bash_lib('mapfile -t a < <(launch_argv d2 g); printf "<%s>\\n" "${a[@]}"', tmp_path)
    assert "<mppi_g_robots:=pode1 pode2 pode3>" in r.stdout.splitlines()
    r = bash_lib('mapfile -t a < <(launch_argv d2 rpp); printf "<%s>\\n" "${a[@]}"', tmp_path)
    assert "mppi_g" not in r.stdout


def test_write_params_fleet8_sets_max_laps_and_d2_copies(tmp_path):
    r = bash_lib(f"PARAMS_SRC='{PARAMS}' write_params '{tmp_path}/f.yaml' fleet8 && "
                 f"PARAMS_SRC='{PARAMS}' write_params '{tmp_path}/d.yaml' d2", tmp_path)
    assert r.returncode == 0, r.stdout + r.stderr
    src = PARAMS.read_text(encoding="utf-8")
    f8 = (tmp_path / "f.yaml").read_text(encoding="utf-8")
    assert "\nclean_max_laps: 1 " in f8
    diff = [(a, b) for a, b in zip(src.splitlines(), f8.splitlines()) if a != b]
    assert len(diff) == 1 and diff[0][0].startswith("clean_max_laps: 0")
    assert (tmp_path / "d.yaml").read_text(encoding="utf-8") == src


def test_names_free_refuses_an_existing_run_folder(tmp_path):
    (tmp_path / "fleet8_g_2").mkdir()
    r = bash_lib(f"R='{tmp_path}'; names_free fleet8_g_1 && echo free1; "
                 f"names_free fleet8_g_1 fleet8_g_2 || echo taken", tmp_path)
    assert "free1" in r.stdout and "taken" in r.stdout


def test_env_report_names_render_variables(tmp_path):
    r = bash_lib("unset LIBGL_ALWAYS_SOFTWARE; export GALLIUM_DRIVER=llvmpipe; env_report", tmp_path)
    assert "LIBGL_ALWAYS_SOFTWARE=(unset)" in r.stdout and "GALLIUM_DRIVER=llvmpipe" in r.stdout
    assert "--- free -m" in r.stdout and "--- nvidia-smi" in r.stdout


def test_run_all_stops_early_on_a_g_contact_and_retries_discards(tmp_path):
    # one과 metrics를 가짜로 바꿔 차례 제어만 본다
    script = (f"R='{tmp_path}'; "
              "one() { mkdir -p \"$R/$1\"; echo \"$1\" >> \"$R/order\"; return 0; }; "
              "metrics() { case $2 in *fleet8_rpp_1) [ -e \"$R/seen\" ] && return 0; touch \"$R/seen\"; return 3 ;; "
              "*fleet8_g_2) return 4 ;; *) return 0 ;; esac; }; "
              "run_all fleet8_g_1 fleet8_rpp_1 fleet8_g_2 fleet8_rpp_2; echo rc=$?")
    r = bash_lib(script, tmp_path)
    assert "rc=4" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "order").read_text().split() == ["fleet8_g_1", "fleet8_rpp_1", "fleet8_rpp_1", "fleet8_g_2"]
    assert len(list(tmp_path.glob("fleet8_rpp_1.discard_*_1"))) == 1
    assert not (tmp_path / "fleet8_rpp_2").exists()


def test_one_stops_the_chain_when_precheck_fails(tmp_path):
    pre = tmp_path / "pre.sh"
    pre.write_text("#!/bin/bash\necho real topics seen on domain $1; exit 1\n")
    pre.chmod(0o755)
    r = bash_lib(f"unset GZ_CHAIN; R='{tmp_path}/runs'; PRECHECK='{pre}'; DOMAIN=77; one fleet8_g_1; echo rc=$?",
                 tmp_path)
    assert "rc=2" in r.stdout and "domain 77" in r.stdout, r.stdout + r.stderr
    assert not (tmp_path / "runs" / "fleet8_g_1").exists()
    (moved,) = (tmp_path / "runs").glob("fleet8_g_1.precheck_fail_*")
    assert "domain 77" in (moved / "precheck.txt").read_text()


# ---- 검토 반영 ----
def test_a_known_contact_counts_even_when_another_robot_is_unknown():
    truth = far_truth(20)
    truth["pode1"] = straight(0, 10, (1.2, 0.8), (0.998, 0.5)) + straight(10, 20, (0.998, 0.5), (1.3, 0.5))[1:]
    truth["pode2"] = still(0, 20, (0.9, 0.5))
    del truth["pode3"]
    f = facts(truth)
    assert f["contacts"] == 1 and f["min_body_gap"] is None
    assert gm.check_code({**f, "rtf": 1.0, "end_why": "laps_end", "mppi_log": G_RAN, **P_G}) == 4


def test_the_pose_at_the_moving_end_is_not_part_of_the_stall():
    # MOVING 0 ~ 10 s, 10 s에 IDLE: 10 s 자세는 세지 않으므로 MOVING 중 머문 길이는 10 s 밑
    truth = far_truth(40)
    truth["pode1"] = still(0, 30, (0.5, 0.5))
    st = {"pode1": moving(0, 10) + [(10.0, "IDLE", "")], "pode2": [(0.0, "IDLE", "")]}
    assert facts(truth, st)["stalls_10s"] == 0


def test_a_span_open_to_the_record_end_keeps_its_last_pose():
    # 끝까지 MOVING, 0 ~ 10 s 같은 자리: 기록 끝 자세(10 s)까지 넣어 10 s 멈춤 하나
    truth = far_truth(10)
    truth["pode1"] = still(0, 10, (0.5, 0.5))
    st = {"pode1": moving(0, 10), "pode2": [(0.0, "IDLE", "")]}
    assert facts(truth, st)["stalls_10s"] == 1


def test_judge_drops_identical_duplicates_and_refuses_conflicting_ones(tmp_path):
    p = tmp_path / "s.jsonl"
    p.write_text("".join(json.dumps({"facts": r, "discard": []}) + "\n" for r in full()[:-1]), encoding="utf-8")
    rows, _ = judge.load_rows([p, p], "fleet8")
    assert len(rows) == 9 and verdict(rows)[0] == "판정 못 함"
    q = tmp_path / "q.jsonl"
    q.write_text(json.dumps({"facts": row("fleet8_g_1", contacts=2), "discard": []}) + "\n", encoding="utf-8")
    with pytest.raises(SystemExit):
        judge.load_rows([p, q], "fleet8")


def test_names_free_refuses_duplicate_names(tmp_path):
    r = bash_lib(f"R='{tmp_path}'; names_free fleet8_g_1 fleet8_rpp_1 fleet8_g_1 || echo dup", tmp_path)
    assert "dup" in r.stdout and "fleet8_g_1" in r.stdout


# ---- G가 실제로 돌았는지(판 유효 조건)와 g 칸 멈춤 ----
def _ok(**kw):
    base = P_RPP if kw.get("cell") == "rpp" else P_G
    return {"rtf": 1.0, "end_why": "laps_end", "memstop": False, "cell": "g", "contacts": 0,
            "scene": "fleet8", "mppi_log": G_RAN, "stalls_10s": 0, **base, **kw}


def test_a_g_run_without_g_timing_lines_for_a_transport_is_a_setup_error():
    log = {**G_RAN, "pode2": {"FollowPathMPPI_G": 0, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0}}
    assert gm.check_code(_ok(mppi_log=log)) == 5
    assert gm.check_code(_ok(mppi_log=None)) == 5
    # 접촉이 있어도 G가 안 돈 판이면 설정 오류가 먼저다
    assert gm.check_code(_ok(mppi_log=log, contacts=1)) == 5


def test_an_rpp_run_with_g_in_the_log_is_a_setup_error():
    none = {r: {"FollowPathMPPI_G": 0, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0}
            for r in ("pode1", "pode2")}
    assert gm.check_code(_ok(cell="rpp", mppi_log=none)) == 0
    assert gm.check_code(_ok(cell="rpp", mppi_log=G_RAN)) == 5
    assert gm.check_code(_ok(cell="rpp", mppi_log=None)) == 5


def test_the_setup_check_comes_before_the_discard():
    # 기준 3절 · 5절: 설정 오류는 버릴 판이어도 첫 번에 사슬을 멈춘다(12-09 재검토 2차)
    assert gm.check_code(_ok(rtf=0.5, mppi_log=None)) == 5
    assert gm.check_code(_ok(rtf=0.5, param_plugins={}, param_settle={})) == 5
    assert gm.check_code(_ok(rtf=0.5)) == 3


def test_a_g_stall_gives_its_own_code_and_a_contact_wins():
    assert gm.check_code(_ok(stalls_10s=1)) == 6
    assert gm.check_code(_ok(stalls_10s=1, contacts=1)) == 4
    assert gm.check_code(_ok(stalls_10s=None)) == 0
    none = {r: {"FollowPathMPPI_G": 0, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0}
            for r in ("pode1", "pode2")}
    assert gm.check_code(_ok(cell="rpp", mppi_log=none, stalls_10s=2)) == 0


def test_count_log_counts_g_timing_lines_per_robot():
    text = ("[controller_server-12] [WARN] [1.0] [pode1.controller_server]: timing FollowPathMPPI_G n=200\n"
            "[controller_server-30] [WARN] [1.0] [pode2.controller_server]: timing FollowPathMPPI n=3\n")
    c = gm.count_log(text, ("pode1", "pode2"))
    assert c["pode1"]["timing FollowPathMPPI_G"] == 1 and c["pode2"]["timing FollowPathMPPI_G"] == 0


def test_run_all_stops_at_the_second_g_stall_and_on_a_setup_error(tmp_path):
    # g 칸 멈춤(6)은 첫 판은 이어 가고 두 판째에 멈춘다(4). rpp 칸은 6을 받지 않는다
    script = (f"R='{tmp_path}'; "
              "one() { mkdir -p \"$R/$1\"; echo \"$1\" >> \"$R/order\"; return 0; }; "
              "metrics() { case $2 in *_g_1|*_g_2) return 6 ;; *) return 0 ;; esac; }; "
              "run_all fleet8_g_1 fleet8_rpp_1 fleet8_g_2 fleet8_rpp_2; echo rc=$?")
    r = bash_lib(script, tmp_path)
    assert "rc=4" in r.stdout and "second g run with a 10 s stall" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "order").read_text().split() == ["fleet8_g_1", "fleet8_rpp_1", "fleet8_g_2"]
    # 설정 오류(5)는 사슬을 멈춘다(1)
    s2 = tmp_path / "s2"
    s2.mkdir()
    script = (f"R='{s2}'; "
              "one() { mkdir -p \"$R/$1\"; echo \"$1\" >> \"$R/order\"; return 0; }; "
              "metrics() { return 5; }; run_all fleet8_g_1 fleet8_rpp_1; echo rc=$?")
    r = bash_lib(script, s2)
    assert "rc=1" in r.stdout and "SETUP ERROR" in r.stdout, r.stdout + r.stderr
    assert (s2 / "order").read_text().split() == ["fleet8_g_1"]


def test_judge_is_unknown_when_g_did_not_run_or_rpp_has_g():
    rows = full()
    rows[0] = row("fleet8_g_1", g_lines=0)
    v, _ = verdict(rows)
    assert v == judge.UNKNOWN
    rows = full()
    rows[-1] = row("fleet8_rpp_5", g_lines=2)
    v, _ = verdict(rows)
    assert v == judge.UNKNOWN


# ---- 12-09 Codex 검토(기준 · 도구 추가분) 반영 ----
P_G = {"param_plugins": {r: "String values are: ['FollowPath', 'FollowPathGoal', 'FollowPathMPPI', 'FollowPathMPPI_G']"
                         for r in ("pode1", "pode2", "pode3")},
       "param_settle": {r: "Boolean value is: True" for r in ("pode1", "pode2")}}
P_RPP = {"param_plugins": {r: "String values are: ['FollowPath', 'FollowPathGoal', 'FollowPathMPPI']"
                           for r in ("pode1", "pode2", "pode3")}, "param_settle": {}}


def test_moving_then_blocked_in_one_place_is_one_stall():
    truth = far_truth(40)
    truth["pode1"] = still(0, 20, (0.5, 0.5))
    st = {"pode1": moving(0, 6) + moving(6, 12, state="BLOCKED") + [(12.0, "IDLE", "")],
          "pode2": [(0.0, "IDLE", "")]}
    assert facts(truth, st)["stalls_10s"] == 1


def test_read_meta_reads_the_param_lines(tmp_path):
    (tmp_path / "run_meta.txt").write_text(
        "[fleet8_g_1] start x code=abc build=/b scene=fleet8\n"
        "param pode1 controller_plugins: String values are: ['FollowPath', 'FollowPathMPPI_G'] \n"
        "param pode1 FollowPathMPPI_G.delay_comp_settle_enabled: Boolean value is: True \n", encoding="utf-8")
    m = gm.read_meta(tmp_path)
    assert m["code"] == "abc" and "'FollowPathMPPI_G'" in m["param_plugins"]["pode1"]
    assert "True" in m["param_settle"]["pode1"]


def test_setup_needs_the_params_as_well_as_the_log():
    g = _ok(**P_G)
    assert gm.check_code(g) == 0
    assert gm.check_code({**g, "param_settle": {"pode1": "Boolean value is: True",
                                                 "pode2": "Boolean value is: False"}}) == 5
    assert gm.check_code({**g, "param_plugins": {"pode1": P_G["param_plugins"]["pode1"],
                                                  "pode2": "Node not found"}}) == 5
    assert gm.check_code({**g, "param_plugins": {}, "param_settle": {}}) == 5
    none = {r: {"FollowPathMPPI_G": 0, "delay_comp_settle": 0, "timing FollowPathMPPI_G": 0} for r in ("pode1", "pode2")}
    r = _ok(cell="rpp", mppi_log=none, **P_RPP)
    assert gm.check_code(r) == 0
    assert gm.check_code({**r, "param_plugins": {**P_RPP["param_plugins"], "pode3": P_G["param_plugins"]["pode3"]}}) == 5
    assert gm.check_code({**r, "param_plugins": {"pode1": P_RPP["param_plugins"]["pode1"]}}) == 5  # pode2 모름


def test_a_contact_in_a_g_run_stops_even_when_the_run_is_discarded():
    assert gm.check_code(_ok(rtf=0.5, contacts=1, **P_G)) == 4
    assert gm.check_code(_ok(rtf=0.5, contacts=None, **P_G)) == 3
    assert gm.check_code(_ok(rtf=0.5, stalls_10s=1, **P_G)) == 3  # 버린 판의 멈춤은 세지 않는다


def test_judge_fails_on_a_g_stall_even_with_too_few_runs():
    rows = [row("fleet8_g_1"), row("fleet8_rpp_1"), row("fleet8_g_2", stalls=1)]
    v, items = verdict(rows)
    assert v == judge.FAIL and items["J4"] == judge.FAIL


def test_judge_counts_a_contact_in_a_discarded_g_run(tmp_path):
    lines = [{"facts": r, "discard": []} for r in full()]
    lines.append({"facts": {**row("fleet8_g_6", contacts=1), "rtf": 0.5}, "discard": ["rtf 0.5"]})
    lines.append({"facts": {**row("fleet8_rpp_6", contacts=2), "rtf": 0.5}, "discard": ["rtf 0.5"]})
    p = tmp_path / "s.jsonl"
    p.write_text("\n".join(json.dumps(x) for x in lines), encoding="utf-8")
    rows, extra = judge.load_rows([p], "fleet8")
    assert [r["run"] for r in extra] == ["fleet8_g_6"]
    v, items = judge.judge("fleet8", rows, [], extra)
    assert v == judge.FAIL and items["J1"] == judge.FAIL


def test_run_all_keeps_the_g_stall_count_across_restarts(tmp_path):
    (tmp_path / "gstall_fleet8.txt").write_text("fleet8_g_1\n")
    script = (f"R='{tmp_path}'; "
              "one() { mkdir -p \"$R/$1\"; echo \"$1\" >> \"$R/order\"; return 0; }; "
              "metrics() { case $2 in *_g_2) return 6 ;; *) return 0 ;; esac; }; "
              "run_all fleet8_g_2 fleet8_rpp_2 fleet8_g_3; echo rc=$?")
    r = bash_lib(script, tmp_path)
    assert "rc=4" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "order").read_text().split() == ["fleet8_g_2"]
    assert (tmp_path / "gstall_fleet8.txt").read_text().split() == ["fleet8_g_1", "fleet8_g_2"]


# ---- 12-09 Codex 재검토 2차 반영 ----
def _main(monkeypatch, run_dir, load=None, pre=None):
    if load is not None:
        monkeypatch.setattr(gm, "load", load)
    if pre is not None:
        monkeypatch.setattr(gm, "pre_discard", pre)
    monkeypatch.setattr(sys, "argv", ["g_metrics.py", "--check", str(run_dir)])
    with pytest.raises(SystemExit) as e:
        gm.main()
    return e.value.code


def test_check_reads_the_bag_even_for_an_abnormal_end(monkeypatch, tmp_path):
    # 비정상 끝 · MEMSTOP이어도 bag을 읽어 G가 돈 판의 접촉을 놓치지 않는다
    f = _ok(end_why="interrupted", memstop=True, contacts=1)
    assert _main(monkeypatch, tmp_path, load=lambda run: f, pre=lambda run: ["interrupted"]) == 4
    assert _main(monkeypatch, tmp_path, load=lambda run: {**f, "contacts": 0},
                 pre=lambda run: ["interrupted"]) == 3


def test_check_falls_back_to_discard_only_when_the_bag_cannot_be_read(monkeypatch, tmp_path):
    def unreadable(run):
        raise gm.BagUnreadable("bag unreadable")
    monkeypatch.setattr(gm, "setup_facts", lambda run: _ok())
    assert _main(monkeypatch, tmp_path, load=unreadable, pre=lambda run: ["memstop"]) == 3
    with pytest.raises(gm.BagUnreadable):
        _main(monkeypatch, tmp_path, load=unreadable, pre=lambda run: [])
    # 설정 확인은 bag 없이도 먼저 한다(재검토 3차)
    monkeypatch.setattr(gm, "setup_facts", lambda run: _ok(param_plugins={}))
    assert _main(monkeypatch, tmp_path, load=unreadable, pre=lambda run: ["memstop"]) == 5


def test_an_analysis_error_is_not_hidden_as_a_discard(monkeypatch, tmp_path):
    def bug(run):
        raise ZeroDivisionError("metric bug")
    with pytest.raises(ZeroDivisionError):
        _main(monkeypatch, tmp_path, load=bug, pre=lambda run: ["interrupted"])


def test_load_wraps_only_the_bag_read(monkeypatch, tmp_path):
    def no_bag(path, topics):
        raise RuntimeError("could not open")
    monkeypatch.setattr(gm, "read_bag", no_bag)
    with pytest.raises(gm.BagUnreadable):
        gm.load(tmp_path / "fleet8_g_1")


def test_setup_facts_reads_log_and_meta_without_the_bag(tmp_path):
    d = tmp_path / "fleet8_g_1"
    d.mkdir()
    (d / "launch.log").write_text("[pode1.controller_server] timing FollowPathMPPI_G calls=10\n"
                                  "[pode2.controller_server] timing FollowPathMPPI_G calls=10\n", encoding="utf-8")
    (d / "run_meta.txt").write_text("[fleet8_g_1] start code=abc build=/b\n" + "".join(
        f"param {r} controller_plugins: String values are: ['FollowPath', 'FollowPathMPPI_G'] \n"
        f"param {r} FollowPathMPPI_G.delay_comp_settle_enabled: Boolean value is: True \n"
        for r in ("pode1", "pode2")), encoding="utf-8")
    f = gm.setup_facts(d)
    assert f["cell"] == "g" and gm.g_setup_ok(f)
    (d / "launch.log").write_text("", encoding="utf-8")
    assert not gm.g_setup_ok(gm.setup_facts(d))


def test_judge_does_not_blame_g_for_a_run_where_g_did_not_run():
    bad = {**row("fleet8_g_2", contacts=1, stalls=1), "param_plugins": {}}
    rows = [row("fleet8_g_1"), row("fleet8_rpp_1"), bad]
    v, items = verdict(rows)
    assert v == judge.UNKNOWN and "J1" not in items and "J4" not in items
    extra = [{**row("fleet8_g_6", contacts=1), "param_settle": {}}]
    v, items = judge.judge("fleet8", full(), [], extra)
    assert "J1" not in items or items["J1"] != judge.FAIL


def test_run_all_refuses_a_scene_already_stopped(tmp_path):
    (tmp_path / "gstall_fleet8.txt").write_text("fleet8_g_1\nfleet8_g_2\n")
    script = (f"R='{tmp_path}'; "
              "one() { echo \"$1\" >> \"$R/order\"; return 0; }; metrics() { return 0; }; "
              "run_all fleet8_g_3 fleet8_rpp_3; echo rc=$?")
    r = bash_lib(script, tmp_path)
    assert "rc=4" in r.stdout and not (tmp_path / "order").exists(), r.stdout + r.stderr


def test_run_all_remembers_a_contact_stop(tmp_path):
    script = (f"R='{tmp_path}'; "
              "one() { mkdir -p \"$R/$1\"; echo \"$1\" >> \"$R/order\"; return 0; }; "
              "metrics() { case $2 in *_g_2) return 4 ;; *) return 0 ;; esac; }; "
              "run_all fleet8_g_2 fleet8_rpp_2; echo rc=$?; run_all fleet8_rpp_2 fleet8_g_3; echo rc=$?")
    r = bash_lib(script, tmp_path)
    assert r.stdout.splitlines().count("rc=4") == 2, r.stdout + r.stderr
    assert (tmp_path / "order").read_text().split() == ["fleet8_g_2"]
    assert "fleet8_g_2" in (tmp_path / "stop_fleet8.txt").read_text()


def test_gz_running_sees_only_real_gz_sim_processes(tmp_path):
    # 다른 세션의 감시 줄처럼 명령줄 가운데에 "gz sim" 글자만 든 프로세스는 Gazebo가 아니다
    fake = subprocess.Popen([BASH, "-c", 'echo "gz sim running=1" > /dev/null; sleep 30'])
    try:
        r = bash_lib("gz_running && echo yes || echo no", tmp_path)
        assert r.stdout.strip().splitlines()[-1] == "no" or subprocess.run(
            ["pgrep", "-f", "^gz sim( |$)"], capture_output=True).returncode == 0
        real = subprocess.Popen([BASH, "-c", 'exec -a "gz sim -r -s fake.sdf" sleep 30'])
        try:
            import time
            time.sleep(0.3)
            r = bash_lib("gz_running && echo yes || echo no", tmp_path)
            assert r.stdout.strip().splitlines()[-1] == "yes", r.stdout + r.stderr
        finally:
            real.kill()
    finally:
        fake.kill()


def test_param_get_retries_until_a_value_and_drops_rcl_warnings(tmp_path):
    # 판 1회차(12-09 13:28): --no-daemon 조회가 발견을 놓쳐 "Node not found"가 났다
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    fake = bin_dir / "ros2"
    fake.write_text("#!/bin/bash\n"
                    "echo x >> \"$CALLS\"\n"
                    "echo '[WARN] [1.2] [rcl]: ROS_LOCALHOST_ONLY is deprecated' >&2\n"
                    "[ $(wc -l < \"$CALLS\") -ge 3 ] && echo \"Boolean value is: True\" || echo 'Node not found'\n")
    fake.chmod(0o755)
    calls = tmp_path / "calls"
    r = bash_lib(f"export PATH='{bin_dir}':$PATH CALLS='{calls}' PARAM_PAUSE=0; "
                 "param_get /pode1/controller_server x", tmp_path)
    assert r.stdout.strip() == "Boolean value is: True", r.stdout + r.stderr
    assert len(calls.read_text().split()) == 3
    calls.unlink()
    fake.write_text("#!/bin/bash\necho x >> \"$CALLS\"\necho 'Node not found'\n")
    r = bash_lib(f"export PATH='{bin_dir}':$PATH CALLS='{calls}' PARAM_PAUSE=0; "
                 "param_get /pode1/controller_server x", tmp_path)
    assert "Node not found" in r.stdout and len(calls.read_text().split()) == 3


def test_param_finish_waits_a_bounded_time_and_appends_what_it_has(tmp_path):
    # 조회는 배경에서 돌고, 판 끝에서는 PARAM_WAIT s까지만 기다린다(판 끝 처리를 늦추지 않게)
    (tmp_path / "run_meta.txt").write_text("[x] start\n")
    (tmp_path / "params.txt").write_text("param pode1 controller_plugins: Node not found\n")
    import time
    t0 = time.time()
    r = bash_lib(f"sleep 60 & p=$!; PARAM_WAIT=1 param_finish $p '{tmp_path}'; kill -0 $p 2>/dev/null && echo alive || echo gone",
                 tmp_path)
    assert time.time() - t0 < 10 and r.stdout.strip().endswith("gone"), r.stdout + r.stderr
    assert "param pode1" in (tmp_path / "run_meta.txt").read_text()
    r = bash_lib(f"param_finish '' '{tmp_path}'; echo rc=$?", tmp_path)
    assert "rc=0" in r.stdout


def test_load_wait_waits_until_the_load_is_low_twice_in_a_row(tmp_path):
    # 12-09 14:26~14:48: 다른 세션 부하(load1 평균 37 · 54)로 실시간 비 0.94 · 0.85, 판 앞 부하 관문
    la = tmp_path / "loadavg"
    la.write_text("40.00 30.00 20.00 3/900 1\n")
    flip = subprocess.Popen([BASH, "-c", f"sleep 1.5; echo '5.00 9.00 9.00 1/900 1' > '{la}'"])
    import time
    t0 = time.time()
    r = bash_lib(f"LOADAVG='{la}' LOAD_MAX=16 LOAD_PAUSE=0.5 load_wait fleet8_g_1; echo rc=$?", tmp_path)
    flip.wait()
    assert "rc=0" in r.stdout and time.time() - t0 >= 1.5, r.stdout + r.stderr
    assert "waiting for load1 < 16" in r.stdout
    r = bash_lib(f"LOADAVG='{la}' LOAD_MAX=16 LOAD_PAUSE=0.1 load_wait fleet8_g_1; echo rc=$?", tmp_path)
    assert r.stdout.strip() == "rc=0"  # 처음부터 낮으면 말없이 지나간다
