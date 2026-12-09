"""lattice_gz 도구 시험(ROS 없이): 장면 만들기, 판정 규칙, 목표 근처 기록, 그림."""
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gz_summary as gs  # noqa: E402
import make_scenes as ms  # noqa: E402


def test_scenes_use_the_headless_leg_poses_rpp_only_and_five_runs():
    scenes = ms.build()
    assert set(scenes) == set(gs.SCENES)
    oo = scenes["oo_oi"]
    assert (oo["start"]["x"], oo["start"]["y"], oo["goal"]["x"], oo["goal"]["y"]) == (0.18, 0.62, 0.49, 0.625)
    assert oo["goal"]["yaw_deg"] == 110.0
    for name, data in scenes.items():
        assert data["controllers"] == ["FollowPathGoal"]
        assert data["repeats"] == gs.REPEATS == 5
        assert data["scenarios"] == {name: []}


def test_written_scene_files_match_the_generator():
    import yaml
    for name, data in ms.build().items():
        on_disk = yaml.safe_load((HERE / "scenes" / f"{name}.yaml").read_text(encoding="utf-8"))
        assert on_disk == data


def rec_for(scene, *, status="SUCCEEDED", end=None, rtf=1.0, start_ok=True, stall_s=0.0, dy=0.0):
    """출발에서 도착까지 곧게 가는 가짜 기록(20 Hz). stall_s만큼 중간에 선다."""
    cfg = gs.load_cfg(scene)
    st, gl = cfg["start"], cfg["goal"]
    end = end or (gl["x"], gl["y"])
    pts, t = [], 0.0
    n = 60
    heading = math.atan2(end[1] - st["y"], end[0] - st["x"])
    for i in range(n + 1):
        f = i / n
        pts.append([t, st["x"] + (end[0] - st["x"]) * f, st["y"] + (end[1] - st["y"]) * f + dy,
                    math.radians(gl["yaw_deg"]) if i == n else heading])
        t += 0.1
        if i == n // 2 and stall_s:
            for _ in range(int(stall_s / 0.1)):
                pts.append([t, pts[-1][1], pts[-1][2], heading])
                t += 0.1
    cmd = [[p[0], 0.1, 0.0] for p in pts]
    wall = t / rtf
    return {"truth": pts, "cmd": cmd, "scan_min": [], "movers": [],
            "plans": [[0.0, [p[1:3] for p in pts]]],
            "scenario": scene, "controller": "FollowPathGoal", "repeat": 0, "status": status,
            "t_start": 0.0, "t_end": t, "retried": False, "pose_errors": 0,
            "start_pose": [st["x"], st["y"], math.radians(st["yaw_deg"])], "replaced": False,
            "start_ok": start_ok, "movers_names": [], "cpu_s": None, "wall_s": wall,
            "wall_t0": 0.0, "wall_t1": wall, "ctl_pid": None}


def row(scene="oi_me", **kw):
    cfg = gs.load_cfg(scene)
    return gs.run_row(rec_for(scene, **kw), cfg, gs.mt.footprint(), gs.mt.arena_rects())


def test_a_clean_run_passes_every_must_item():
    r = row()
    assert r["ok"] and r["valid"] and r["fails"] == []
    assert r["near_s"] is not None and r["end_yaw_err_deg"] == pytest.approx(0.0, abs=1e-6)
    assert r["plan_m"] == pytest.approx(r["path_m"], rel=1e-6)


def test_failures_are_named_by_kind():
    assert row(status="ABORTED")["fails"] == ["실패(ABORTED)"]
    assert row(end=(1.2, 0.55))["fails"] == ["실패(SUCCEEDED)"]  # 도착 0.10 m 밖이면 성공이 아니다
    assert "10 s 멈춤" in row(stall_s=10.5)["fails"]
    assert "접촉" in row(dy=-0.2)["fails"]  # 남쪽 진열대를 지나가게 밀면 몸이 닿는다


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
    v[("me_q2", "lattice_noae_pad0")] = "판정 불가"
    assert gs.overall(v) == "판정 불가"
    v[("oi_me", "lattice_noae_pad0")] = "실패"
    assert gs.overall(v) == "실패"


def test_summary_and_plots_from_cell_folders(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    for scene in gs.SCENES:
        for variant in gs.VARIANTS:
            legs = gs.cell_dir(tmp_path, scene, variant) / "legs"
            legs.mkdir(parents=True)
            for i in range(5):
                (legs / f"{scene}_FollowPathGoal_{i}.json").write_text(json.dumps(rec_for(scene)))
            (legs.parent / "done").touch()  # run_gz.sh가 launch를 마치고 남기는 표지
    assert gs.main([str(tmp_path)]) == 0
    text = capsys.readouterr().out
    assert "Lattice 갈래 판정: **통과**" in text
    assert all((tmp_path / "plots" / f"{s}.png").stat().st_size > 0 for s in gs.SCENES)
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
WRITER = """import json, sys
sys.path.insert(0, %r)
import test_gz_tools as t
scene, legs = sys.argv[1], sys.argv[2]
for i in range(5):
    open(f"{legs}/{scene}_FollowPathGoal_{i}.json", "w").write(json.dumps(t.rec_for(scene)))
"""


def chain(tmp_path, broken, **extra):
    import os
    import subprocess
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


def test_chain_runs_six_cells_with_the_planner_args_and_summarizes(tmp_path):
    pytest.importorskip("matplotlib")
    rc, out, args = chain(tmp_path, broken=0)
    assert rc == 0
    assert all((gs.cell_dir(out, s, v) / "done").exists() for s in gs.SCENES for v in gs.VARIANTS)
    lat = "global_planner:=lattice global_footprint:=poly global_footprint_padding:=0 lattice_analytic_expansion:=false"
    assert args == ["", lat, lat, "", "", lat]
    assert "Lattice 갈래 판정: **통과**" in (out / "summary.md").read_text()


def test_chain_retries_one_broken_launch_then_stops_on_the_second(tmp_path):
    rc, out, _ = chain(tmp_path, broken=1)
    assert rc == 0
    assert (out / "oo_oi__navfn.try1").is_dir() and (out / "oo_oi__navfn" / "done").exists()
    (tmp_path / "again").mkdir()
    rc, out, _ = chain(tmp_path / "again", broken=2)
    assert rc == 3
    assert not (out / "oo_oi__navfn" / "done").exists()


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
    half = gs.cell_dir(out, "oo_oi", "navfn") / "legs"  # 앞 사슬이 launch 도중 끊겨 done 없이 남은 칸
    half.mkdir(parents=True)
    (half / "oo_oi_FollowPathGoal_0.json").write_text("{}")
    rc, out, _ = chain(tmp_path, broken=0)
    assert rc == 0
    assert (out / "oo_oi__navfn.try1" / "legs" / "oo_oi_FollowPathGoal_0.json").exists()
    assert (gs.cell_dir(out, "oo_oi", "navfn") / "done").exists()
    # 이미 불완전 launch가 하나 있으면, 끊긴 칸은 두 번째라서 멈춘다
    out2 = tmp_path / "again" / "out"
    (out2 / "me_q2__navfn.try1").mkdir(parents=True)
    (gs.cell_dir(out2, "oo_oi", "navfn") / "legs").mkdir(parents=True)
    rc, _, args = chain(tmp_path / "again", broken=0)
    assert rc == 3 and args == []
