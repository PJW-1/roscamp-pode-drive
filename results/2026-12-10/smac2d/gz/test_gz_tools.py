"""smac2d/gz 도구 시험(ROS 없이): 장면, 설정 인자, 칸 · 전체 판정(합 규칙 포함), collision ahead 사건 세기,
길 바꿈 수, 사슬 순서와 멈춤, BENCH 환경 고정. 라티스 4차(2a79cfc2 lattice_gz4/test_gz_tools.py)를 바탕으로 했다."""
import gzip
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_summary as gs  # noqa: E402
import make_scenes as ms  # noqa: E402

GZ4 = "2a79cfc2"  # 라티스 4차 장면을 가져온 커밋


# ---- 장면 ----
def test_scenes_are_the_five_judged_scenes_in_chain_order_rpp_five_runs_and_record_the_keeper():
    scenes = ms.build()
    assert tuple(scenes) == gs.SCENES == ("e3q2_cart_aisle", "me_q2", "e3q2_cart_side", "oo_oi", "oi_me")
    want = {"e3q2_cart_side": ["side_cart"], "e3q2_cart_aisle": ["demo_cart"]}
    for name, data in scenes.items():
        assert data["controllers"] == ["FollowPathGoal"]
        assert data["repeats"] == gs.REPEATS == 5
        assert data["record_kept"] is True
        assert data["scenarios"] == {name: want.get(name, [])}
        assert data.get("static_always", False) is (name in want)
        assert ("record_costmap" in data) is (name == "e3q2_cart_aisle")
    assert scenes["e3q2_cart_aisle"]["record_costmap"] == {
        "costmap": "local_costmap/costmap", "footprint": "local_costmap/published_footprint"}


def test_scenes_equal_the_lattice_gz4_scene_files():
    root = HERE.parents[3]
    for name, data in ms.build().items():
        got = subprocess.run(["git", "-C", str(root), "show", f"{GZ4}:results/2026-12-10/lattice_gz4/scenes/{name}.yaml"],
                             capture_output=True, text=True)
        if got.returncode != 0:
            pytest.skip(f"{GZ4}가 없다")
        assert yaml.safe_load(got.stdout) == data
        assert (HERE / "scenes" / f"{name}.yaml").read_text(encoding="utf-8") == got.stdout


def test_written_scene_files_match_the_generator():
    for name, data in ms.build().items():
        assert yaml.safe_load((HERE / "scenes" / f"{name}.yaml").read_text(encoding="utf-8")) == data


# ---- 가짜 판 기록 ----
# 카트 장면의 가짜 길: 옆면 카트는 카트와 벽 사이 가운데(y 0.13), 통로 카트는 카트와 진열대 사이 가운데(y 0.275)
CART_WAY = {"e3q2_cart_side": [(0.80, 0.13), (0.92, 0.13)], "e3q2_cart_aisle": [(0.80, 0.275), (0.92, 0.275)]}


def rec_for(scene, *, status="SUCCEEDED", end=None, rtf=1.0, start_ok=True, stall_s=0.0, dy=0.0,
            keep_log=None, spin_turns=0.0, slow=1.0, plan=None, wall_t0=0.0):
    """출발에서 도착까지 가는 가짜 기록(10 Hz). 카트 장면은 통로를 지난다. stall_s만큼 중간에 선다.
    spin_turns만큼(바퀴) 출발점에서 제자리로 돈다. slow배만큼 느리게 간다."""
    cfg = gs.load_cfg(scene)
    st, gl = cfg["start"], cfg["goal"]
    end = end or (gl["x"], gl["y"])
    way = [(st["x"], st["y"]), *CART_WAY.get(scene, []), end]
    pts, t = [], 0.0
    heading = math.atan2(way[1][1] - way[0][1], way[1][0] - way[0][0])
    for k in range(int(spin_turns * 36)):  # 10°씩
        pts.append([t, st["x"], st["y"] + dy, heading + math.radians(10 * k)])
        t += 0.1
    n = int(60 * slow)
    seg = len(way) - 1
    for i in range(n + 1):
        f = i / n * seg
        j = min(int(f), seg - 1)
        a, b = way[j], way[j + 1]
        g = f - j
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        pts.append([t, a[0] + (b[0] - a[0]) * g, a[1] + (b[1] - a[1]) * g + dy,
                    math.radians(gl["yaw_deg"]) if i == n else heading])
        t += 0.1
        if i == n // 2 and stall_s:
            for _ in range(int(stall_s / 0.1)):
                pts.append([t, pts[-1][1], pts[-1][2], heading])
                t += 0.1
    cmd = [[p[0], 0.1, 0.0] for p in pts]
    wall = t / rtf
    names = cfg["scenarios"][scene]
    movers = [[p[0]] + [list(gs.mv.pose_at(cfg["movers"][m], 0.0)) for m in names] for p in pts] if names else []
    rec = {"truth": pts, "cmd": cmd, "scan_min": [], "movers": movers,
           "plans": [[0.0, plan if plan is not None else [p[1:3] for p in pts]]],
           "scenario": scene, "controller": "FollowPathGoal", "repeat": 0, "status": status,
           "t_start": 0.0, "t_end": t, "retried": False, "pose_errors": 0,
           "start_pose": [st["x"], st["y"], math.radians(st["yaw_deg"])], "replaced": False,
           "start_ok": start_ok, "movers_names": list(names), "cpu_s": None, "wall_s": wall,
           "wall_t0": wall_t0, "wall_t1": wall_t0 + wall, "ctl_pid": None}
    if keep_log is not None:
        rec["keep_log"] = keep_log
        rec["kept_plans"] = [[0.5, [p[1:3] for p in pts]]]
    return rec


def row(scene="oi_me", warns=(), **kw):
    cfg = gs.load_cfg(scene)
    return gs.run_row(rec_for(scene, **kw), cfg, gs.mt.footprint(), gs.mt.arena_rects(), gs.shelf_corners(), warns)


def test_a_clean_run_is_valid_and_clean_in_every_scene():
    for scene in gs.SCENES:
        r = row(scene)
        assert r["ok"] and r["valid"] and r["clean"] and r["fails"] == [], (scene, r["body_min_m"])
        assert r["time_s"] == pytest.approx(6.1)
        assert (r["cart_min_m"] is None) is (scene not in CART_WAY)
        assert r["corner_min_m"] is not None and r["corner_min_m"] > 0


def test_failures_are_named_by_kind():
    assert row(status="ABORTED")["fails"] == ["실패(ABORTED)"]
    assert row(end=(1.2, 0.55))["fails"] == ["실패(SUCCEEDED)"]  # 도착 0.10 m 밖이면 성공이 아니다
    r = row(stall_s=10.5)
    assert "10 s 멈춤" in r["fails"] and not r["clean"]
    assert "접촉" in row(dy=-0.2)["fails"]
    r = row("e3q2_cart_aisle", dy=-0.06)  # 통로에서 남쪽으로 밀면 카트에 닿는다
    assert "접촉" in r["fails"] and r["cart_min_m"] == pytest.approx(0.0, abs=0.005)


def test_cart_distance_is_the_body_to_cart_gap():
    r = row("e3q2_cart_side")  # 몸 가운데 y 0.13, 카트 아래 면 y 0.264, 몸 반폭 0.056
    assert 0.05 < r["cart_min_m"] <= 0.264 - 0.13 - 0.056 + 1e-6


def test_corner_min_finds_the_nearest_shelf_corner():
    corners = gs.shelf_corners()
    body = gs.mt.footprint()
    cx, cy = corners[0]
    rec = rec_for("oi_me")
    rec["truth"] = [[0.0, cx - 0.2, cy, 0.0], [0.1, cx - 0.15, cy, 0.0]]
    rec["t_end"] = 0.1
    d, where = gs.corner_min(rec, body, corners)
    front = max(p[0] for p in body)
    assert where == (cx, cy) and d == pytest.approx(0.15 - front, abs=1e-6)


def test_spin_in_place_adds_turning_only_while_the_robot_stands():
    assert row()["spin_deg"] == pytest.approx(0.0, abs=1e-6)
    assert row(spin_turns=1.0)["spin_deg"] == pytest.approx(360.0, abs=1e-6)


def test_route_changes_count_only_changed_lines_inside_the_leg():
    log = [[-1.0, "changed the route: new plan 0.40 m, old 0.80 m (it is shorter)"],
           [1.0, "kept the route: new plan 0.62 m by another way, kept 0.39 m"],
           [2.0, "changed the route: new plan 0.40 m, old 0.80 m (it is shorter)"],
           [2.5, "the global costmap is not received yet"],
           [3.0, "changed the route: new plan 0.41 m"],
           [99.0, "changed the route: new plan 0.40 m, old 0.80 m (it is shorter)"]]
    r = row(keep_log=log)
    assert (r["changed_n"], r["keep_recorded"]) == (2, True)
    r0 = row()
    assert (r0["changed_n"], r0["keep_recorded"]) == (0, False)
    assert gs.changed_sum([r, r0]) == "2 (기록 없음 1판)"


def test_first_plan_route_of_the_aisle_scene():
    assert row("e3q2_cart_aisle")["route"] == "통로(카트 옆)"
    north = [[0.64, 0.24], [0.70, 0.50], [0.86, 0.50], [1.2, 0.50], [1.66, 0.15]]
    assert row("e3q2_cart_aisle", plan=north)["route"] == "가운데 통로(북쪽)"
    assert gs.route([[0.5, 0.2], [1.0, 0.2]]) == "-"


# ---- collision ahead ----
def warn_line(t, ns="pode1"):
    return (f"[controller_server-12] [WARN] [{t:.9f}] [{ns}.controller_server]: "
            "RegulatedPurePursuitController detected collision ahead!\n")


def test_episodes_join_lines_no_more_than_0_3_s_apart():
    assert gs.episodes([]) == 0
    assert gs.episodes([1.0]) == 1
    assert gs.episodes([1.0, 1.1, 1.4, 1.7]) == 1   # 0.3 s 간격까지 한 사건
    assert gs.episodes([1.0, 1.31]) == 2
    assert gs.episodes([5.0, 1.0, 1.2, 3.0]) == 3   # 정렬해서 센다


def test_warn_lines_map_to_runs_by_the_wall_offset(tmp_path):
    cell = tmp_path / "e3q2_cart_aisle__navfn"
    (cell / "e3q2_cart_aisle").mkdir(parents=True)
    w0 = 1765000000.0
    lines = [warn_line(w0 + t) for t in (1.0, 1.2, 1.4, 3.0, 50.0)]
    lines.insert(2, "[controller_server-12] [WARN] [1765000001.300000000] [pode1.controller_server]: other\n")
    (cell / "e3q2_cart_aisle" / "launch_1.out").write_text("".join(lines[:3]))
    with gzip.open(cell / "e3q2_cart_aisle" / "launch_2.out.gz", "wt") as f:
        f.write("".join(lines[3:]))
    warns = gs.warn_times(cell, "e3q2_cart_aisle")
    assert warns == pytest.approx([w0 + 1.0, w0 + 1.2, w0 + 1.4, w0 + 3.0, w0 + 50.0])
    # 판 하나: sim t_start 0 = 벽시계 w0, 판은 sim 6.1 s 길이. 50 s 줄은 판 밖
    r = row("e3q2_cart_aisle", warns=warns, wall_t0=w0)
    assert r["ahead_n"] == 2
    rec = rec_for("e3q2_cart_aisle", wall_t0=w0)
    rec["t_start"], rec["t_end"] = 100.0, 106.1  # sim 시각이 달라도 벽시계 차로 옮긴다
    rec["truth"] = [[p[0] + 100.0, *p[1:]] for p in rec["truth"]]
    assert gs.run_warns(rec, warns) == pytest.approx([w0 + 1.0, w0 + 1.2, w0 + 1.4, w0 + 3.0])
    assert gs.run_warns(dict(rec, wall_t0=w0 + 2.0), warns) == pytest.approx([w0 + 3.0])


# ---- 칸 판정 · 전체 판정 ----
def fake(fails=(), valid=True):
    return {"fails": list(fails), "valid": valid}


def test_cell_verdict_needs_five_valid_clean_runs():
    assert gs.verdict([fake()] * 5) == "통과"
    assert gs.verdict([fake()] * 5, complete=False) == "판정 불가"
    assert gs.verdict([fake()] * 4) == "판정 불가"
    assert gs.verdict([fake()] * 4 + [fake(valid=False)]) == "판정 불가"
    assert gs.verdict([fake()] * 4 + [fake(["접촉"])]) == "실패"
    assert gs.verdict([fake()] * 4 + [fake(["접촉"])], complete=False) == "실패"
    assert gs.verdict([fake()] * 4 + [fake(["접촉"], valid=False)]) == "판정 불가"


def test_low_rtf_moved_start_truth_gap_or_pose_error_makes_a_run_invalid():
    assert row(rtf=0.79)["valid"] is False and row(rtf=0.8)["valid"] is True
    assert row(start_ok=False)["valid"] is False
    rec = rec_for("oi_me")
    rec["truth"] = rec["truth"][:20] + rec["truth"][23:]
    assert gs.run_row(rec, gs.load_cfg("oi_me"), gs.mt.footprint(), gs.mt.arena_rects(),
                      gs.shelf_corners())["valid"] is False
    rec = rec_for("e3q2_cart_side")
    rec["pose_errors"] = 1
    assert gs.run_row(rec, gs.load_cfg("e3q2_cart_side"), gs.mt.footprint(), gs.mt.arena_rects(),
                      gs.shelf_corners())["valid"] is False


def all_pass(nav_means=(10.0, 50.0), smac_means=(10.0, 50.0)):
    v = {(s, var): "통과" for s in gs.SCENES for var in gs.VARIANTS}
    m = {(s, "navfn"): nav_means for s in gs.SCENES}
    m.update({(s, gs.SMAC): smac_means for s in gs.SCENES})
    return v, m


def test_overall_needs_all_smac_cells_to_pass_and_both_sums_not_worse():
    v, m = all_pass()
    res = gs.overall(v, m)
    assert res["text"] == "Smac 2D 후보" and res["sums"] == {"navfn": [50.0, 250.0], gs.SMAC: [50.0, 250.0]}
    assert gs.overall(*all_pass(smac_means=(9.0, 40.0)))["text"] == "Smac 2D 후보"
    assert gs.overall(*all_pass(smac_means=(10.1, 40.0)))["text"] == "NavFn 그대로"   # 시간 합이 더 김
    assert gs.overall(*all_pass(smac_means=(9.0, 50.1)))["text"] == "NavFn 그대로"    # 회전 합이 더 큼
    v, m = all_pass()
    v[("oo_oi", "navfn")] = "실패"  # NavFn 칸 실패는 판정을 바꾸지 않는다
    assert gs.overall(v, m)["text"] == "Smac 2D 후보"


def test_overall_leaves_out_a_scene_where_navfn_has_no_successful_run():
    v, m = all_pass(nav_means=(10.0, 50.0), smac_means=(10.0, 50.0))
    m[("me_q2", gs.SMAC)] = (100.0, 900.0)   # 이 장면은 합에서 빠진다
    m[("me_q2", "navfn")] = None
    v[("me_q2", "navfn")] = "실패"
    res = gs.overall(v, m)
    assert res["text"] == "Smac 2D 후보" and res["left_out"] == ["me_q2"]
    assert res["sums"][gs.SMAC] == [40.0, 200.0]
    v[("me_q2", gs.SMAC)] = "판정 불가"  # 빠진 장면도 Smac 2D 칸은 통과해야 한다
    assert gs.overall(v, m)["text"] == "판정 불가"
    line = gs.overall_line(gs.overall(*all_pass()), None)
    assert "구간 시간 합 Smac 2D 50.0 s / NavFn 50.0 s" in line and "제자리 회전 합 Smac 2D 250° / NavFn 250°" in line


def test_overall_is_undecided_when_a_smac_cell_is_undecided_or_not_run_and_navfn_on_a_smac_fail():
    v, m = all_pass()
    v[("oi_me", gs.SMAC)] = "판정 불가"
    assert gs.overall(v, m)["text"] == "판정 불가"
    v, m = all_pass()
    del v[("oi_me", gs.SMAC)]
    assert gs.overall(v, m)["text"] == "판정 불가"
    v = {("e3q2_cart_aisle", gs.SMAC): "실패"}  # 첫 칸에서 멈춘 사슬
    assert gs.overall(v, {})["text"] == "NavFn 그대로"


def test_overall_is_undecided_when_a_navfn_cell_did_not_run_or_is_undecided():
    # 판 전 검토 뒤에 조임: 빼는 장면은 NavFn 칸이 끝까지 돌아 판정이 난 경우뿐이다
    v, m = all_pass()
    del v[("oi_me", "navfn")]
    m[("oi_me", "navfn")] = None
    assert gs.overall(v, m)["text"] == "판정 불가"
    v, m = all_pass()
    v[("oi_me", "navfn")] = "판정 불가"
    m[("oi_me", "navfn")] = None
    assert gs.overall(v, m)["text"] == "판정 불가"
    # 모든 장면에서 NavFn이 끝까지 돌고 성공이 없으면 다섯 장면을 모두 뺀다(Smac 2D만 통과)
    v, m = all_pass()
    for sc in gs.SCENES:
        v[(sc, "navfn")] = "실패"
        m[(sc, "navfn")] = None
    res = gs.overall(v, m)
    assert res["text"] == "Smac 2D 후보" and res["left_out"] == list(gs.SCENES)


def test_scene_means_use_successful_valid_runs_only():
    good = row("oi_me")
    slow = row("oi_me", slow=2.0)
    bad = row("oi_me", status="ABORTED", slow=3.0)
    invalid = row("oi_me", rtf=0.5, slow=3.0)
    t, spin = gs.scene_means([good, slow, bad, invalid])
    assert t == pytest.approx((good["time_s"] + slow["time_s"]) / 2)
    assert gs.scene_means([bad, invalid]) is None


def write_cell(out, scene, variant, n=5, done=True, **kw):
    legs = gs.cell_dir(out, scene, variant) / "legs"
    legs.mkdir(parents=True)
    for i in range(n):
        (legs / f"{scene}_FollowPathGoal_{i}.json").write_text(json.dumps(rec_for(scene, **kw)))
    if done:
        (legs.parent / "done").touch()


def test_cell_mode_exit_codes(tmp_path):
    write_cell(tmp_path, "oo_oi", "navfn")
    write_cell(tmp_path, "oo_oi", gs.SMAC, stall_s=12.0)
    write_cell(tmp_path, "oi_me", "navfn", done=False)
    assert gs.main([str(tmp_path), "--cell", "oo_oi", "navfn"]) == 0
    assert gs.main([str(tmp_path), "--cell", "oo_oi", gs.SMAC]) == 1
    assert gs.main([str(tmp_path), "--cell", "oi_me", "navfn"]) == 2
    assert gs.main([str(tmp_path), "--cell", "me_q2", "navfn"]) == 2   # 돌지 않은 칸
    bad = gs.cell_dir(tmp_path, "me_q2", gs.SMAC) / "legs"
    bad.mkdir(parents=True)
    (bad / "x.json").write_text("{")   # 읽기 실패도 실패(1)가 아니라 판정 불가
    assert gs.main([str(tmp_path), "--cell", "me_q2", gs.SMAC]) == 2


def test_summary_and_plots_from_cell_folders(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    for scene in gs.SCENES:
        write_cell(tmp_path, scene, "navfn", slow=1.5, keep_log=[[1.0, "changed the route: new plan 0.4 m"]])
        write_cell(tmp_path, scene, gs.SMAC, keep_log=[])
    assert gs.main([str(tmp_path)]) == 0
    text = capsys.readouterr().out
    assert "전체 판정: **Smac 2D 후보**" in text
    assert "| E-3→Q2 통로 카트 | RPP + Smac 2D | 예 | 5(5) | 5 | 0 | 0 | 통과 |" in text
    assert "| E-3→Q2 통로 카트 | RPP + NavFn | 칸 | 성공 5/5 | 9.1 | 0 |" in text
    assert "| 5 | 통로(카트 옆) 5 |" in text
    assert all((tmp_path / "plots" / f"{s}.png").stat().st_size > 0 for s in gs.SCENES)


# ---- run_gz.sh 사슬(가짜 bench, 임시 잠금) ----
STUB = """#!/usr/bin/env bash
# 가짜 run_bench: BROKEN_FILE에 적힌 수만큼은 판 기록 없이 1로 끝나고, 그 뒤로는 판 5개를 쓴다
out=$1; scene=$2
n=$(cat "$BROKEN_FILE" 2>/dev/null || echo 0)
echo "$BENCH_LAUNCH_ARGS" >> "$ARGS_FILE"
echo "$(basename "$out") noise=${BENCH_LIDAR_NOISE-unset} repeats=${BENCH_REPEATS-unset} ctl=${BENCH_CONTROLLERS-unset} bag=${BENCH_BAG_REGEX-unset} gap=${BENCH_LOCK_GAP_S-unset} ovr=${BENCH_OVERRIDES-unset} lock=${BENCH_LOCK-unset} domain=${BENCH_DOMAIN-unset} cfg=$(basename "${BENCH_CONFIG-unset}")" >> "$ENV_FILE"
if [ "$n" -gt 0 ]; then echo $((n - 1)) > "$BROKEN_FILE"; echo "bench: Nav2 did not come up"; exit 1; fi
mkdir -p "$out/legs"
python3 "$WRITE_RECS" "$scene" "$(basename "$out")" "$out/legs"
echo "bench $scene: 5/5 repeats, 0 resets"
"""
WRITER = """import json, os, sys
sys.path.insert(0, %r)
import test_gz_tools as t
scene, cell, legs = sys.argv[1], sys.argv[2], sys.argv[3]
stall = float(os.environ.get("STALL_" + cell, "0"))  # 이 칸의 판을 stall s만큼 멈추게 쓴다(실패)
rtf = float(os.environ.get("RTF_" + cell, "1"))      # 낮으면 판이 무효(판정 불가)
for i in range(5):
    open(f"{legs}/{scene}_FollowPathGoal_{i}.json", "w").write(json.dumps(t.rec_for(scene, stall_s=stall, rtf=rtf)))
"""


def chain(tmp_path, broken=0, timeout=900, **extra):
    stub, writer = tmp_path / "stub.sh", tmp_path / "write.py"
    stub.write_text(STUB)
    writer.write_text(WRITER % str(HERE))
    (tmp_path / "broken").write_text(str(broken))
    env = dict(os.environ, RUN_BENCH=str(stub), WRITE_RECS=str(writer), GZ_CHECK_INSTALL="0",
               BROKEN_FILE=str(tmp_path / "broken"), ARGS_FILE=str(tmp_path / "args"),
               ENV_FILE=str(tmp_path / "env"),
               LOCK_A=str(tmp_path / "a.lock"), LOCK_B=str(tmp_path / "b.lock"), MIN_START_MB="0",
               GZ_INSTALL=str(tmp_path))  # 빈 설치: setup.bash만 있다
    env.update(extra)
    (tmp_path / "setup.bash").write_text("")
    out = tmp_path / "out"
    rc = subprocess.run(["bash", str(HERE / "run_gz.sh"), str(out)], env=env, capture_output=True,
                        text=True, timeout=timeout).returncode
    args = tmp_path / "args"
    return rc, out, (args.read_text().splitlines() if args.exists() else [])


NAV = "nav_map_variant:=a1 global_planner:=navfn plan_keep_log_level:=info"
SMAC = "nav_map_variant:=a1 global_planner:=smac2d plan_keep_log_level:=info"
ORDER = [("e3q2_cart_aisle", "smac2d"), ("e3q2_cart_aisle", "navfn"), ("me_q2", "navfn"), ("me_q2", "smac2d"),
         ("e3q2_cart_side", "smac2d"), ("e3q2_cart_side", "navfn"), ("oo_oi", "navfn"), ("oo_oi", "smac2d"),
         ("oi_me", "smac2d"), ("oi_me", "navfn")]
ARGS = {"navfn": NAV, "smac2d": SMAC}


def test_chain_runs_ten_cells_in_alternating_order_with_the_variant_args(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, args = chain(tmp_path)
    assert rc == 0
    assert args == [ARGS[v] for _, v in ORDER]
    assert sorted(d.parent.name for d in out.glob("*/done")) == sorted(f"{s}__{v}" for s, v in ORDER)
    summary = (out / "summary.md").read_text()
    assert "전체 판정: **Smac 2D 후보**" in summary and not (out / "STOPPED").exists()


def test_bench_env_is_pinned_and_outer_bench_values_are_unset(tmp_path):
    rc, out, _ = chain(tmp_path, BENCH_LIDAR_NOISE="0.02", BENCH_REPEATS="2", BENCH_CONTROLLERS="FollowPathMPPI",
                       BENCH_BAG_REGEX=".*", BENCH_LOCK_GAP_S="999", BENCH_OVERRIDES="/x.yaml", BENCH_LOCK="/y",
                       BENCH_DOMAIN="61", BENCH_CONFIG="/z.yaml", RTF_e3q2_cart_aisle__smac2d="0.5")
    assert rc == 4   # 첫 칸에서 멈추게(빨리 끝냄)
    line = (tmp_path / "env").read_text().splitlines()[0]
    assert line == ("e3q2_cart_aisle__smac2d noise=0.003 repeats=unset ctl=unset bag=unset gap=unset ovr=unset "
                    "lock= domain=75 cfg=e3q2_cart_aisle.yaml")


def test_a_failed_smac_cell_stops_the_chain(tmp_path):
    rc, out, args = chain(tmp_path, STALL_me_q2__smac2d="12")
    assert rc == 4
    assert (out / "STOPPED").read_text().strip() == "Smac 2D me_q2 실패: NavFn 그대로"
    assert args == [ARGS[v] for _, v in ORDER[:4]]
    assert "전체 판정: **NavFn 그대로**" in (out / "summary.md").read_text()


def test_a_failed_navfn_cell_does_not_stop_the_chain(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, args = chain(tmp_path, STALL_e3q2_cart_aisle__navfn="12", STALL_oo_oi__navfn="12")
    assert rc == 0 and len(args) == 10 and not (out / "STOPPED").exists()
    assert "NavFn 실패는 기록만 하고 계속한다" in (out / "runs.txt").read_text()
    assert "전체 판정: **Smac 2D 후보**" in (out / "summary.md").read_text()


def test_an_undecided_cell_stops_the_chain_for_either_variant(tmp_path):
    (tmp_path / "a").mkdir()
    rc, out, args = chain(tmp_path / "a", RTF_e3q2_cart_aisle__navfn="0.5")
    assert rc == 4 and "판정 불가" in (out / "STOPPED").read_text() and len(args) == 2
    (tmp_path / "b").mkdir()
    rc, out, args = chain(tmp_path / "b", RTF_me_q2__smac2d="0.5")
    assert rc == 4 and "me_q2:smac2d 판정 불가" in (out / "STOPPED").read_text() and len(args) == 4
    assert "전체 판정: **판정 불가**" in (out / "summary.md").read_text()


def test_chain_retries_one_broken_launch_then_stops_on_the_second(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, _ = chain(tmp_path, broken=1)
    assert rc == 0
    first = gs.cell_dir(out, "e3q2_cart_aisle", "smac2d")
    assert first.with_name(first.name + ".try1").is_dir() and (first / "done").exists()
    (tmp_path / "again").mkdir()
    rc, out, _ = chain(tmp_path / "again", broken=2)
    assert rc == 3 and "불완전 launch가 두 번째" in (out / "STOPPED").read_text()
    assert not (gs.cell_dir(out, "e3q2_cart_aisle", "smac2d") / "done").exists()


def test_a_stopped_chain_refuses_to_run_again_on_the_same_folder(tmp_path):
    rc, out, _ = chain(tmp_path, broken=2)
    assert rc == 3 and (out / "STOPPED").exists()
    rc, _, args = chain(tmp_path, broken=0)
    assert rc == 6 and len(args) == 2  # 앞 사슬의 launch 둘뿐


def test_done_cells_are_skipped_and_judged_again(tmp_path):
    pytest.importorskip("matplotlib")
    out = tmp_path / "out"
    for scene, variant in ORDER[:3]:
        write_cell(out, scene, variant)
    rc, out, args = chain(tmp_path)
    assert rc == 0 and args == [ARGS[v] for _, v in ORDER[3:]]
    assert (out / "runs.txt").read_text().count("이미 끝남, 건너뜀") == 3
    # done이지만 판정 전에 끊긴 Smac 2D 실패 칸은 다시 돌 때 멈춘다
    (tmp_path / "x").mkdir()
    write_cell(tmp_path / "x" / "out", "e3q2_cart_aisle", "smac2d", stall_s=12.0)
    rc, out, args = chain(tmp_path / "x")
    assert rc == 4 and args == [] and "Smac 2D e3q2_cart_aisle 실패" in (out / "STOPPED").read_text()


def test_an_interrupted_cell_counts_as_a_broken_launch(tmp_path):
    out = tmp_path / "out"
    write_cell(out, "e3q2_cart_aisle", "smac2d", n=1, done=False)
    rc, out, args = chain(tmp_path, RTF_me_q2__navfn="0.5")
    assert rc == 4 and len(args) == 3   # 끊긴 칸을 다시 돌고 지나감(me_q2 navfn 판정 불가에서 멈춤)
    first = gs.cell_dir(out, "e3q2_cart_aisle", "smac2d")
    assert first.with_name(first.name + ".try1").is_dir() and (first / "done").exists()
    out2 = tmp_path / "again" / "out"
    (out2 / "oo_oi__navfn.try1").mkdir(parents=True)
    write_cell(out2, "e3q2_cart_aisle", "smac2d", n=1, done=False)
    rc, _, args = chain(tmp_path / "again")
    assert rc == 3 and args == []


def test_the_chain_checks_the_install_before_launching(tmp_path):
    rc, _, args = chain(tmp_path, GZ_CHECK_INSTALL="1")  # 빈 설치에는 fleet_gz_sim이 없다
    assert rc == 2 and args == []


def test_scripts_parse():
    assert subprocess.run(["bash", "-n", str(HERE / "run_gz.sh")]).returncode == 0


def test_chain_uses_the_second_slot_when_the_first_is_held(tmp_path):
    """12-11 19시 두 칸 규칙: LOCK_A를 남이 쥐고 있으면 LOCK_ALT(두 번째 칸)를 잡아 돈다."""
    import fcntl
    pytest.importorskip("matplotlib")
    held = open(tmp_path / "a.lock", "a")
    fcntl.flock(held, fcntl.LOCK_EX)  # 다른 창이 칸 1을 쥔 상태
    try:
        rc, out, args = chain(tmp_path, timeout=150, LOCK_B=str(tmp_path / "a.lock"),
                              LOCK_ALT=str(tmp_path / "alt.lock"))
    finally:
        held.close()
    assert rc == 0
    assert len(args) == len(ORDER)
    assert "alt.lock" in (out / "runs.txt").read_text()
