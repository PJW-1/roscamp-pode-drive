"""lattice_gz4 도구 시험(ROS 없이): 장면 만들기(옆면 카트 · 참고 통로 카트), 판정 규칙, 기록만 하는 값(출발 전
제자리 회전 · 제자리 회전 누적 · 길 유지 판단 줄), 비교 표, 그림, 사슬(참고 칸 포함), 판 전 첫 계획 판단.
3차(../lattice_gz3/test_gz_tools.py)를 바탕으로 했다."""
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_summary as gs  # noqa: E402
import make_scenes as ms  # noqa: E402
import plan_check as pc  # noqa: E402


def test_scenes_use_the_headless_leg_poses_rpp_only_five_runs_and_record_the_keeper():
    scenes = ms.build()
    assert set(scenes) == set(gs.SCENES) | set(gs.REFERENCE)
    assert set(ms.REFERENCE) == set(gs.REFERENCE) == {"e3q2_cart_aisle"}
    oo = scenes["oo_oi"]
    assert (oo["start"]["x"], oo["start"]["y"], oo["goal"]["x"], oo["goal"]["y"]) == (0.18, 0.62, 0.49, 0.625)
    assert oo["goal"]["yaw_deg"] == 110.0
    for name in ("e3q2_cart_side", "e3q2_cart_aisle"):
        cart = scenes[name]
        assert (cart["start"]["x"], cart["start"]["y"], cart["goal"]["x"], cart["goal"]["y"]) == (0.64, 0.24, 1.66, 0.15)
    want = {"e3q2_cart_side": ["side_cart"], "e3q2_cart_aisle": ["demo_cart"]}
    for name, data in scenes.items():
        assert data["controllers"] == ["FollowPathGoal"]
        assert data["repeats"] == gs.REPEATS == 5
        assert data["record_kept"] is True
        assert data["scenarios"] == {name: want.get(name, [])}
        assert data.get("static_always", False) is (name in want)
        # local costmap 기록은 참고 장면에만(판정 장면의 판 조건은 3차와 같게)
        assert ("record_costmap" in data) is (name == "e3q2_cart_aisle")


def test_the_three_hall_scenes_and_the_aisle_scene_are_the_third_stage_scenes():
    import yaml
    old_dir = HERE.parent / "lattice_gz3" / "scenes"
    for name, data in ms.build().items():
        if name == "e3q2_cart_side":
            continue
        old = yaml.safe_load((old_dir / f"{'e3q2_cart' if name == 'e3q2_cart_aisle' else name}.yaml")
                             .read_text(encoding="utf-8"))
        new = dict(data)
        new.pop("record_costmap", None)
        new["movers"] = {k: v for k, v in new["movers"].items() if k != "side_cart"}
        if name == "e3q2_cart_aisle":
            new["scenarios"] = {"e3q2_cart": new["scenarios"][name]}
        assert new == old


def test_the_side_cart_sits_on_the_shelf_bottom_face_with_a_0_264_m_gap_to_the_wall():
    cart = ms.SIDE_CART
    assert cart["size"] == [0.12, 0.10, 0.25] and cart["speed"] == 0.0 and cart["path"] == [[0.859, 0.314]]
    (cx, cy), (sx, sy) = cart["path"][0], cart["size"][:2]
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    assert (x0, x1, y0, y1) == pytest.approx((0.799, 0.919, 0.264, 0.364))
    rects = gs.mt.arena_rects()
    above = min(min(p[1] for p in r) for r in rects
                if min(p[1] for p in r) >= y1 - 1e-9 and min(p[0] for p in r) < x1 and max(p[0] for p in r) > x0)
    below = max(max(p[1] for p in r) for r in rects
                if max(p[1] for p in r) <= y0 and min(p[0] for p in r) < x1 and max(p[0] for p in r) > x0)
    assert above == pytest.approx(y1)  # 진열대 아래 면에 붙음
    assert y0 - below == pytest.approx(0.264)
    # 판 전 확인이 쓰는 카트 자리와 같다
    assert pc.CART == pytest.approx((x0, y0, x1, y1))


def test_the_demo_cart_leaves_a_0_14_to_0_19_m_aisle_to_the_shelf_and_no_way_by_the_wall():
    cart = ms.DEMO_CART
    assert cart["size"] == [0.12, 0.10, 0.25] and cart["speed"] == 0.0 and len(cart["path"]) == 1
    (cx, cy), (sx, sy) = cart["path"][0], cart["size"][:2]
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    rects = gs.mt.arena_rects()
    # 카트 위(북쪽) 면에서 위로 가장 가까운 고체 면, 아래 면에서 아래로 가장 가까운 고체 면
    above = min(min(p[1] for p in r) for r in rects
                if min(p[1] for p in r) >= y1 and min(p[0] for p in r) < x1 and max(p[0] for p in r) > x0)
    below = max(max(p[1] for p in r) for r in rects
                if max(p[1] for p in r) <= y0 and min(p[0] for p in r) < x1 and max(p[0] for p in r) > x0)
    assert above - y1 == pytest.approx(0.1765)
    assert 0.14 <= above - y1 <= 0.19
    assert y0 - below == pytest.approx(0.0875)
    body_width = 0.112
    assert y0 - below < body_width < above - y1
    # 곧은 선 E-3 -> Q2는 카트 자리에서 몸 아래 끝이 카트에 걸린다(통로나 돌아가는 길이 필요)
    sx_, sy_, gx, gy = 0.64, 0.24, 1.66, 0.15
    y_at = sy_ + (gy - sy_) * (cx - sx_) / (gx - sx_)
    assert y_at - body_width / 2 < y1


def test_written_scene_files_match_the_generator():
    import yaml
    for name, data in ms.build().items():
        on_disk = yaml.safe_load((HERE / "scenes" / f"{name}.yaml").read_text(encoding="utf-8"))
        assert on_disk == data


# 카트 장면의 가짜 길: 옆면 카트는 카트와 벽 사이 가운데(y 0.13), 통로 카트는 카트와 진열대 사이 가운데(y 0.275)
CART_WAY = {"e3q2_cart_side": [(0.80, 0.13), (0.92, 0.13)], "e3q2_cart_aisle": [(0.80, 0.275), (0.92, 0.275)]}


def rec_for(scene, *, status="SUCCEEDED", end=None, rtf=1.0, start_ok=True, stall_s=0.0, dy=0.0,
            keep_log=None, spin_turns=0.0):
    """출발에서 도착까지 가는 가짜 기록(10 Hz). 카트 장면은 통로를 지난다. stall_s만큼 중간에 선다.
    spin_turns만큼(바퀴) 출발점에서 제자리로 돈다. keep_log가 None이 아니면 길 유지 기록을 넣는다."""
    cfg = gs.load_cfg(scene)
    st, gl = cfg["start"], cfg["goal"]
    end = end or (gl["x"], gl["y"])
    way = [(st["x"], st["y"]), *CART_WAY.get(scene, []), end]
    pts, t = [], 0.0
    heading = math.atan2(way[1][1] - way[0][1], way[1][0] - way[0][0])
    for k in range(int(spin_turns * 36)):  # 10°씩
        pts.append([t, st["x"], st["y"] + dy, heading + math.radians(10 * k)])
        t += 0.1
    n = 60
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
            "plans": [[0.0, [p[1:3] for p in pts]]],
            "scenario": scene, "controller": "FollowPathGoal", "repeat": 0, "status": status,
            "t_start": 0.0, "t_end": t, "retried": False, "pose_errors": 0,
            "start_pose": [st["x"], st["y"], math.radians(st["yaw_deg"])], "replaced": False,
            "start_ok": start_ok, "movers_names": list(names), "cpu_s": None, "wall_s": wall,
            "wall_t0": 0.0, "wall_t1": wall, "ctl_pid": None}
    if keep_log is not None:
        rec["keep_log"] = keep_log
        rec["kept_plans"] = [[0.5, [p[1:3] for p in pts]]]
    return rec


def row(scene="oi_me", **kw):
    cfg = gs.load_cfg(scene)
    return gs.run_row(rec_for(scene, **kw), cfg, gs.mt.footprint(), gs.mt.arena_rects())


def test_a_clean_run_passes_every_must_item():
    r = row()
    assert r["ok"] and r["valid"] and r["fails"] == []
    for scene in CART_WAY:  # 카트 옆 가운데로 지나면 카트에 닿지 않는다
        r = row(scene)
        assert r["ok"] and r["valid"] and r["fails"] == [], (scene, r["body_min_m"])
    assert r["near_s"] is not None and r["end_yaw_err_deg"] == pytest.approx(0.0, abs=1e-6)
    assert r["plan_m"] == pytest.approx(r["path_m"], rel=1e-6)


def test_failures_are_named_by_kind():
    assert row(status="ABORTED")["fails"] == ["실패(ABORTED)"]
    assert row(end=(1.2, 0.55))["fails"] == ["실패(SUCCEEDED)"]  # 도착 0.10 m 밖이면 성공이 아니다
    assert "10 s 멈춤" in row(stall_s=10.5)["fails"]
    assert "접촉" in row(dy=-0.2)["fails"]  # 남쪽 진열대를 지나가게 밀면 몸이 닿는다
    assert "접촉" in row("e3q2_cart_aisle", dy=-0.06)["fails"]  # 통로에서 남쪽으로 밀면 카트에 닿는다
    assert "접촉" in row("e3q2_cart_side", dy=0.09)["fails"]  # 옆면 카트 아래에서 북쪽으로 밀면 카트에 닿는다


def test_spin_in_place_adds_turning_only_while_the_robot_stands():
    assert row()["spin_deg"] == pytest.approx(0.0, abs=1e-6)
    # 10°씩 36점 + 출발 방향으로 돌아오는 한 칸(출발점에 선 채) = 360°
    assert row(spin_turns=1.0)["spin_deg"] == pytest.approx(360.0, abs=1e-6)


def test_keep_lines_count_only_decisions_inside_the_leg():
    log = [[-1.0, "kept the route: new plan 0.62 m by another way, kept 0.39 m"],
           [1.0, "kept the route: new plan 0.62 m by another way, kept 0.39 m"],
           [2.0, "changed the route: new plan 0.40 m, old 0.80 m (it is shorter)"],
           [2.5, "the global costmap is not received yet"],
           [99.0, "changed the route: new plan 0.40 m, old 0.80 m (it is shorter)"]]
    r = row(keep_log=log)
    assert (r["kept_n"], r["changed_n"], r["kept_plans_n"], r["keep_recorded"]) == (1, 1, 1, True)
    r0 = row()
    assert (r0["kept_n"], r0["changed_n"], r0["keep_recorded"]) == (0, 0, False)
    assert gs.keep_sum([r, r0]) == "1 · 1 (기록 없음 1판)"


def test_a_gap_in_the_truth_record_makes_a_run_invalid():
    rec = rec_for("oi_me")
    rec["truth"] = rec["truth"][:20] + rec["truth"][23:]  # 0.3 s 빈 곳(참값은 30 Hz)
    r = gs.run_row(rec, gs.load_cfg("oi_me"), gs.mt.footprint(), gs.mt.arena_rects())
    assert r["truth_covered"] is False and r["valid"] is False
    rec = rec_for("oi_me")
    rec["truth"] = rec["truth"][:-3]  # 끝 0.3 s가 없다
    r = gs.run_row(rec, gs.load_cfg("oi_me"), gs.mt.footprint(), gs.mt.arena_rects())
    assert r["truth_covered"] is False and r["valid"] is False
    assert row()["truth_covered"] is True


def test_low_rtf_or_moved_start_makes_a_run_invalid():
    assert row(rtf=0.79)["valid"] is False
    assert row(rtf=0.8)["valid"] is True
    assert row(start_ok=False)["valid"] is False


def test_a_failed_obstacle_placement_makes_a_run_invalid():
    # 카트를 놓지 못했으면 기록상 위치와 실제가 달라 접촉 0을 믿을 수 없다
    rec = rec_for("e3q2_cart_side")
    rec["pose_errors"] = 1
    r = gs.run_row(rec, gs.load_cfg("e3q2_cart_side"), gs.mt.footprint(), gs.mt.arena_rects())
    assert r["fails"] == [] and r["valid"] is False
    assert row("e3q2_cart_side")["valid"] is True


def test_start_turn_counts_turning_before_the_robot_first_moves():
    r = row(spin_turns=1.0)  # 출발점에서 10°씩 36점(0.1 s 간격) 돈 뒤 출발(0.02 m 넘는 데 두세 점 더)
    assert 3.6 < r["start_wait_s"] <= 3.9
    r0 = row()
    assert r0["start_wait_s"] <= 0.3 and r0["start_turn_s"] == pytest.approx(0.0)
    rec = rec_for("oi_me", spin_turns=1.0)
    rec["cmd"] = [[p[0], 0.0, 0.8] if p[0] < 3.6 else [p[0], 0.1, 0.0] for p in rec["truth"]]
    m = gs.start_turn(rec, gs.load_cfg("oi_me"))
    assert m["start_turn_s"] == pytest.approx(3.5, abs=0.15)


def fake(fails=(), valid=True):
    return {"fails": list(fails), "valid": valid}


def test_verdict_needs_five_valid_clean_runs():
    assert gs.verdict([fake()] * 5) == "통과"
    assert gs.verdict([fake()] * 5, complete=False) == "판정 불가"  # launch가 끝나지 않은 칸
    assert gs.verdict([fake()] * 4 + [fake(["접촉"])], complete=False) == "실패"
    assert gs.verdict([fake()] * 4) == "판정 불가"
    assert gs.verdict([fake()] * 4 + [fake(valid=False)]) == "판정 불가"
    assert gs.verdict([fake()] * 4 + [fake(["접촉"])]) == "실패"
    # 유효하지 않은 판의 실패는 통과도 실패도 아니다
    assert gs.verdict([fake()] * 4 + [fake(["접촉"], valid=False)]) == "판정 불가"


def test_repeated_counts_the_same_failure_twice():
    assert gs.repeated([fake(["접촉"]), fake(), fake(["10 s 멈춤"])]) == []
    assert gs.repeated([fake(["접촉"]), fake(["접촉"], valid=False)]) == ["접촉"]


def test_overall_is_the_lattice_cells_only():
    v = {(s, var): "통과" for s in gs.SCENES for var in gs.VARIANTS}
    assert gs.overall(v) == "통과"
    v[("oo_oi", "navfn")] = "실패"
    assert gs.overall(v) == "통과"
    v[("e3q2_cart_side", "navfn")] = "실패"
    assert gs.overall(v) == "통과"
    v[("me_q2", gs.LATTICE)] = "판정 불가"
    assert gs.overall(v) == "판정 불가"
    v[("e3q2_cart_side", gs.LATTICE)] = "실패"
    assert gs.overall(v) == "실패"


def test_summary_and_plots_from_cell_folders(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    for scene, variant in gs.cells():
        legs = gs.cell_dir(tmp_path, scene, variant) / "legs"
        legs.mkdir(parents=True)
        for i in range(5):
            log = [[1.0, "kept the route: new plan 0.62 m by another way, kept 0.39 m"]]
            # 참고 칸은 멈춘 판이어도 Lattice 판정을 바꾸지 않는다
            stall = 12.0 if scene in gs.REFERENCE else 0.0
            rec = rec_for(scene, keep_log=log, stall_s=stall)
            (legs / f"{scene}_FollowPathGoal_{i}.json").write_text(json.dumps(rec))
        (legs.parent / "done").touch()  # run_gz.sh가 launch를 마치고 남기는 표지
    assert gs.main([str(tmp_path)]) == 0
    text = capsys.readouterr().out
    assert "Lattice 갈래 판정: **통과**" in text
    assert "| E-3→Q2 옆면 카트 | RPP + NavFn | 0 | 1.0 | kept the route" in text
    assert "| E-3→Q2 통로 카트(3차, 참고) | RPP + NavFn | 예 | 5(5) | 5 | 0 | 5 | 참고(판정 안 함) |" in text
    assert "### NavFn 대 Lattice (기록만, 판정 안 함)" in text
    assert all((tmp_path / "plots" / f"{s}.png").stat().st_size > 0 for s in [*gs.SCENES, *gs.REFERENCE])
    assert gs.main([str(tmp_path), "--repeated", "oo_oi", "navfn"]) == 0


# ---- run_gz.sh 사슬(가짜 bench, 임시 잠금) ----
STUB = """#!/usr/bin/env bash
# 가짜 run_bench: BROKEN_FILE에 적힌 수만큼은 판 기록 없이 1로 끝나고, 그 뒤로는 판 5개를 쓴다
out=$1; scene=$2
n=$(cat "$BROKEN_FILE" 2>/dev/null || echo 0)
echo "$BENCH_LAUNCH_ARGS" >> "$ARGS_FILE"
if [ "$n" -gt 0 ]; then echo $((n - 1)) > "$BROKEN_FILE"; echo "bench: Nav2 did not come up"; exit 1; fi
mkdir -p "$out/legs"
python3 "$WRITE_RECS" "$scene" "$out/legs"
echo "bench $scene: 5/5 repeats, 0 resets"
"""
WRITER = """import json, os, sys
sys.path.insert(0, %r)
import test_gz_tools as t
scene, legs = sys.argv[1], sys.argv[2]
stall = float(os.environ.get("STALL_" + scene, "0"))  # 이 장면의 판을 stall s만큼 멈추게 쓴다
for i in range(5):
    open(f"{legs}/{scene}_FollowPathGoal_{i}.json", "w").write(json.dumps(t.rec_for(scene, stall_s=stall)))
"""


PASS_PLAN = [[0.64, 0.24], [0.70, 0.15], [0.86, 0.13], [1.2, 0.14], [1.66, 0.15]]
DETOUR_PLAN = [[0.64, 0.24], [0.70, 0.50], [1.2, 0.50], [1.66, 0.15]]


def write_plans(folder, lattice_points=PASS_PLAN):
    """판 전 확인 결과(plan_check.py call이 남기는 꼴)."""
    folder.mkdir(parents=True, exist_ok=True)
    for v in pc.VARIANTS:
        pts = lattice_points if v != "navfn" else PASS_PLAN
        (folder / f"{v}.path.json").write_text(json.dumps({"variant": v, "error_code": 0, "points": pts}))


def chain(tmp_path, broken, plans="pass", **extra):
    import os
    import subprocess
    if plans:
        write_plans(tmp_path / "out" / "plan_check", PASS_PLAN if plans == "pass" else DETOUR_PLAN)
    stub, writer = tmp_path / "stub.sh", tmp_path / "write.py"
    stub.write_text(STUB)
    writer.write_text(WRITER % str(HERE))
    (tmp_path / "broken").write_text(str(broken))
    env = dict(os.environ, RUN_BENCH=str(stub), WRITE_RECS=str(writer), GZ_CHECK_INSTALL="0",
               BROKEN_FILE=str(tmp_path / "broken"), ARGS_FILE=str(tmp_path / "args"),
               LOCK_A=str(tmp_path / "a.lock"), LOCK_B=str(tmp_path / "b.lock"), MIN_START_MB="0",
               GZ_INSTALL=str(tmp_path))  # 없는 설치: setup.bash source가 실패해도 사슬은 간다
    env.update(extra)
    (tmp_path / "setup.bash").write_text("")
    out = tmp_path / "out"
    rc = subprocess.run(["bash", str(HERE / "run_gz.sh"), str(out)], env=env, capture_output=True,
                        text=True, timeout=600).returncode
    args = tmp_path / "args"
    return rc, out, (args.read_text().splitlines() if args.exists() else [])


NAV = "plan_keep_log_level:=info"
LAT = ("global_planner:=lattice global_footprint:=poly global_footprint_padding:=0.01"
       " lattice_analytic_expansion:=false lattice_primitives:=r005 plan_keep_log_level:=info")


def test_chain_runs_the_eight_judged_cells_in_the_user_order_and_not_the_reference_cell(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, args = chain(tmp_path, broken=0)
    assert rc == 0
    # 사용자 순서(12-10 17:3x): me_q2 -> e3q2_cart_side -> oo_oi -> oi_me, 장면마다 설정 앞뒤를 번갈아
    assert args == [LAT, NAV, NAV, LAT, LAT, NAV, NAV, LAT]
    done = sorted(d.parent.name for d in out.glob("*/done"))
    assert done == sorted(gs.cell_dir(out, s, v).name for s in gs.SCENES for v in gs.VARIANTS)
    assert not gs.cell_dir(out, "e3q2_cart_aisle", "navfn").exists()
    assert "Lattice 갈래 판정: **통과**" in (out / "summary.md").read_text()


def test_the_reference_part_runs_only_the_aisle_cell_even_after_a_stopped_judged_chain(tmp_path):
    rc, out, _ = chain(tmp_path, broken=0, STALL_me_q2="12")  # 판정 칸이 같은 실패 두 번으로 멈춤
    assert rc == 4 and (out / "STOPPED").exists()
    (tmp_path / "args").unlink()
    (out / "plan_check" / "navfn.path.json").unlink()  # 참고 칸은 옆면 카트 확인과 무관
    rc, out, args = chain(tmp_path, broken=0, plans=None, PART="ref", STALL_e3q2_cart_aisle="12")
    assert rc == 0 and args == [NAV]  # 참고 칸의 멈춤은 사슬을 멈추지 않는다
    assert (gs.cell_dir(out, "e3q2_cart_aisle", "navfn") / "done").exists()
    assert (out / "STOPPED").exists()
    rc, _, args = chain(tmp_path, broken=0, plans=None)  # 판정 쪽은 여전히 거절
    assert rc == 6 and args == [NAV]


def test_reference_tries_do_not_count_as_broken_launches_of_the_judged_chain(tmp_path):
    (tmp_path / "out" / "e3q2_cart_aisle__navfn.try1").mkdir(parents=True)  # 참고 칸의 불완전 launch 하나
    rc, out, _ = chain(tmp_path, broken=1)  # 판정 칸 불완전 launch 하나는 다시 돌고 지나간다
    assert rc == 0 and not (out / "STOPPED").exists()


def test_the_reference_part_writes_its_own_summary_and_keeps_the_judged_one(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, _ = chain(tmp_path, broken=0)
    judged = (out / "summary.md").read_text()
    (tmp_path / "args").unlink()
    rc, out, args = chain(tmp_path, broken=0, plans=None, PART="ref")
    assert rc == 0 and args == [NAV]
    assert (out / "summary.md").read_text() == judged
    assert "참고(판정 안 함)" in (out / "summary_ref.md").read_text()


def test_a_stopped_reference_part_keeps_the_judged_stop_reason(tmp_path):
    rc, out, _ = chain(tmp_path, broken=0, STALL_me_q2="12")
    reason = (out / "STOPPED").read_text()
    rc, out, _ = chain(tmp_path, broken=2, plans=None, PART="ref")  # 참고 칸 불완전 launch 두 번
    assert rc == 3
    assert (out / "STOPPED").read_text() == reason and "불완전" in (out / "STOPPED_ref").read_text()
    rc, _, args = chain(tmp_path, broken=0, plans=None, PART="ref")  # 멈춘 참고 칸은 다시 돌지 않는다
    assert rc == 6


def test_the_chain_does_not_launch_without_a_passed_plan_check(tmp_path):
    (tmp_path / "none").mkdir()
    (tmp_path / "detour").mkdir()
    rc, out, args = chain(tmp_path / "none", broken=0, plans=None)
    assert rc == 7 and args == []
    rc, out, args = chain(tmp_path / "detour", broken=0, plans="detour")
    assert rc == 7 and args == []


def test_a_done_cell_left_unchecked_by_an_interrupt_is_still_checked_for_repeated_failures(tmp_path):
    legs = gs.cell_dir(tmp_path / "out", "me_q2", gs.LATTICE) / "legs"  # done은 남겼지만 같은 실패 검사 전에 끊긴 첫 칸
    legs.mkdir(parents=True)
    for i in range(5):
        (legs / f"me_q2_FollowPathGoal_{i}.json").write_text(json.dumps(rec_for("me_q2", stall_s=12.0)))
    (legs.parent / "done").touch()
    rc, out, args = chain(tmp_path, broken=0)
    assert rc == 4 and "같은 실패 두 번" in (out / "STOPPED").read_text() and args == []


def test_the_same_failure_twice_in_a_judged_cell_stops_after_marking_the_launch_done(tmp_path):
    rc, out, args = chain(tmp_path, broken=0, STALL_me_q2="12")
    assert rc == 4 and "같은 실패 두 번" in (out / "STOPPED").read_text()
    assert (gs.cell_dir(out, "me_q2", gs.LATTICE) / "done").exists() and len(args) == 1


def test_chain_retries_one_broken_launch_then_stops_on_the_second(tmp_path):
    rc, out, _ = chain(tmp_path, broken=1)
    assert rc == 0
    first = gs.cell_dir(out, "me_q2", gs.LATTICE)  # 사용자 순서의 첫 칸
    assert first.with_name(first.name + ".try1").is_dir() and (first / "done").exists()
    (tmp_path / "again").mkdir()
    rc, out, _ = chain(tmp_path / "again", broken=2)
    assert rc == 3
    assert not (gs.cell_dir(out, "me_q2", gs.LATTICE) / "done").exists()


def test_a_stopped_chain_refuses_to_run_again_on_the_same_folder(tmp_path):
    rc, out, _ = chain(tmp_path, broken=2)
    assert rc == 3 and (out / "STOPPED").exists()
    rc, _, args = chain(tmp_path, broken=0)  # 같은 폴더, 이번에는 bench가 멀쩡해도
    assert rc == 6
    assert len(args) == 2  # 앞 사슬의 launch 둘뿐, 새 launch 없음


def test_the_chain_checks_the_install_before_launching(tmp_path):
    rc, _, args = chain(tmp_path, broken=0, GZ_CHECK_INSTALL="1")  # 빈 설치에는 fleet_gz_sim이 없다
    assert rc == 2 and args == []


def test_an_interrupted_cell_counts_as_a_broken_launch(tmp_path):
    out = tmp_path / "out"
    half = gs.cell_dir(out, "me_q2", gs.LATTICE) / "legs"  # 앞 사슬이 launch 도중 끊겨 done 없이 남은 첫 칸
    half.mkdir(parents=True)
    (half / "me_q2_FollowPathGoal_0.json").write_text("{}")
    rc, out, _ = chain(tmp_path, broken=0)
    assert rc == 0
    first = gs.cell_dir(out, "me_q2", gs.LATTICE)
    assert (first.with_name(first.name + ".try1") / "legs" / "me_q2_FollowPathGoal_0.json").exists()
    assert (first / "done").exists()
    # 이미 불완전 launch가 하나 있으면, 끊긴 칸은 두 번째라서 멈춘다
    out2 = tmp_path / "again" / "out"
    (out2 / "oo_oi__navfn.try1").mkdir(parents=True)
    (gs.cell_dir(out2, "me_q2", gs.LATTICE) / "legs").mkdir(parents=True)
    rc, _, args = chain(tmp_path / "again", broken=0)
    assert rc == 3 and args == []


# ---- 판 전 첫 계획 확인(plan_check) ----
def test_plan_check_accepts_only_plans_that_pass_south_of_the_side_cart():
    ok, _ = pc.beside([[0.64, 0.24], [0.70, 0.15], [0.86, 0.13], [1.2, 0.14], [1.66, 0.15]])
    assert ok
    assert not pc.beside([[0.64, 0.24], [0.70, 0.50], [1.2, 0.50], [1.66, 0.15]])[0]   # 가운데 통로로 돌아감
    assert not pc.beside([[0.64, 0.24], [0.86, 0.27], [1.66, 0.15]])[0]                  # 카트 자리를 지남
    assert not pc.beside([])[0]


def test_plan_check_paints_the_cart_cells_into_a_map_copy(tmp_path):
    pytest.importorskip("yaml")
    pc.make(tmp_path)
    w, h, px = pc.read_pgm(tmp_path / "map_cart_side.pgm")
    import yaml
    meta = yaml.safe_load((tmp_path / "map_cart_side.yaml").read_text(encoding="utf-8"))
    w0, h0, px0 = pc.read_pgm(pc.bench_params.MAPS / "arena_v7_a.pgm")
    assert (w, h) == (w0, h0) and meta["resolution"] == 0.025
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    cells = pc.cart_cells(meta, w, h)
    changed = {(i % w, i // w) for i in range(w * h) if px[i] != px0[i]}
    # 카트 칸은 모두 막힌 칸이고, 바뀐 칸은 카트 칸뿐이다(진열대와 겹친 맨 윗줄은 원래 막힌 칸)
    assert changed and changed <= set(cells) and all(px[r * w + c] == 0 for c, r in cells)
    xs = [ox + c * res for c, _ in cells]
    ys = [oy + (h - 1 - r) * res for _, r in cells]
    # 칠한 칸은 카트를 덮고, 2.5 cm 칸 단위로 넓힌 것보다 더 번지지 않는다
    assert (min(xs), max(xs) + res, min(ys), max(ys) + res) == pytest.approx((0.775, 0.925, 0.25, 0.375))
    for v in pc.VARIANTS:
        data = yaml.safe_load((tmp_path / f"{v}.params.yaml").read_text(encoding="utf-8"))["pode1"]
        assert data["map_server"]["ros__parameters"]["yaml_filename"] == str(tmp_path / "map_cart_side.yaml")
    lat = yaml.safe_load((tmp_path / "lattice_r005_noae_pad001.params.yaml").read_text(encoding="utf-8"))["pode1"]
    assert lat["global_costmap"]["global_costmap"]["ros__parameters"]["footprint_padding"] == 0.01
