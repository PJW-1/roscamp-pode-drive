"""Smac padding 판정(tools/nav_bench/smac_pad_cells.py): 되돌아가기 · 도킹 항목, 유효 판 고르기, 최종 판정.
ROS 없이 돈다."""
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "nav_bench"))
spec = importlib.util.spec_from_file_location("smac_pad_cells", ROOT / "tools" / "nav_bench" /
                                              "smac_pad_cells.py")
pad = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pad)

N_STOP = [5.0, 5.5, 6.0, 4.5, 5.2, 5.8, 4.9, 5.1, 5.6, 5.3]
S_STOP = [1.0, 1.2, 0.8, 1.1, 0.9, 1.3, 1.0, 0.7, 1.2, 1.1]


def rows(stops, rtf=1.0, ok=True, cell="c"):
    return [{"stop_s": s, "time_s": 40.0 + 0.1 * i, "ok": ok, "collisions": 0, "blocked": 0,
             "rtf": rtf, "end_err_m": 0.02 + 0.001 * i, "end_yaw_err_deg": 2.0 + 0.1 * i,
             "cell": cell, "repeat": i} for i, s in enumerate(stops)]


def backs(n, fail=0, cell="c"):
    """판 n개의 되돌아가기. 실패한 판은 한 번 더 시도해 성공한다."""
    out = []
    for i in range(n):
        if i < fail:
            out.append({"status": "ABORTED", "cell": cell, "repeat": i})
        out.append({"status": "SUCCEEDED", "cell": cell, "repeat": i})
    return out


def passing():
    return [pad.judge_scene(s, rows(N_STOP), rows(S_STOP), backs(10), backs(10))
            for s in pad.SCENES]


def test_the_scene_set_is_stage1_plus_two_dock_scenes():
    assert list(pad.SCENES) == ["f_cart", "hall_cart", "e3_box", "e2_dock", "e3_dock"]
    assert all(p.is_file() for p in pad.SCENES.values())
    assert pad.MIN_RTF == 0.95 and pad.RUNS == 10


def test_clean_cells_pass():
    assert pad.verdict(passing()) == "통과"


def test_one_failed_back_attempt_stops_s_even_in_a_dock_scene():
    for scene in ("hall_cart", "e2_dock"):
        r = pad.judge_scene(scene, rows(N_STOP), rows(S_STOP), backs(10), backs(10, fail=1))
        assert r["B1_back"] is False and r["s_back_fails"] == 1
        results = [r if x["scene"] == scene else x for x in passing()]
        assert pad.verdict(results) == "S 멈춤"


def test_n_back_failures_are_only_recorded():
    r = pad.judge_scene("hall_cart", rows(N_STOP), rows(S_STOP), backs(10, fail=2), backs(10))
    assert r["B1_back"] is True and r["n_back_fails"] == 2


def test_a_dock_failure_in_a_dropped_run_stops_s():
    s = rows(S_STOP) + rows([1.0], rtf=0.5, ok=False)
    r = pad.judge_scene("e3_dock", rows(N_STOP), s, [], [])
    assert r["D1_arrive"] is False and r["s_dropped"] == 1
    assert pad.verdict([r]) == "S 멈춤"


def test_more_s_runs_out_of_the_goal_checker_tolerance_than_n_fails_d2():
    s = rows(S_STOP)
    s[4]["end_err_m"] = 0.06
    r = pad.judge_scene("e2_dock", rows(N_STOP), s, [], [])
    assert r["D2_in_tolerance"] is False and r["s_out_of_goal"] == 1
    s[4]["end_err_m"], s[5]["end_yaw_err_deg"] = 0.02, 7.0
    assert pad.judge_scene("e2_dock", rows(N_STOP), s, [], [])["D2_in_tolerance"] is False
    results = [pad.judge_scene("e2_dock", rows(N_STOP), s, backs(10), backs(10))
               if x["scene"] == "e2_dock" else x for x in passing()]
    assert pad.verdict(results) == "통과 못 함"


def test_a_clearly_worse_end_pose_fails_d3():
    s = rows(S_STOP)
    for r in s:
        r["end_err_m"] += 0.02
    r = pad.judge_scene("e3_dock", rows(N_STOP), s, [], [])
    assert r["D3_precision"] is False and r["end_xy_z"] > 2


def test_dropped_runs_leave_the_scene_undecided_until_filled():
    s = rows(S_STOP[:9]) + rows([1.0], rtf=0.9)
    results = [pad.judge_scene("e2_dock", rows(N_STOP), s, backs(10), backs(10))
               if x["scene"] == "e2_dock" else x for x in passing()]
    assert pad.verdict(results) == "판정 못 함"
    # 보충한 한 판으로 다시 10판
    filled = s + rows([1.1])
    r = pad.judge_scene("e2_dock", rows(N_STOP), filled, backs(10), backs(10))
    assert r["enough"] and r["s_dropped"] == 1


def test_only_the_first_ten_valid_runs_count_but_every_invalid_run_stays():
    extra = rows(S_STOP) + rows([9.0], rtf=0.5) + rows([50.0])
    kept = pad.first_valid(extra)
    assert len(kept) == 11 and [r["stop_s"] for r in kept][-1] == 9.0


def test_the_end_pose_bars_are_the_nav2_goal_checker_values():
    import yaml
    params = yaml.safe_load((ROOT / "pode" / "pode_nav_config" / "params" /
                             "nav2_params.yaml").read_text(encoding="utf-8"))
    checker = params["controller_server"]["ros__parameters"]["general_goal_checker"]
    assert pad.GOAL_XY_M == checker["xy_goal_tolerance"]
    assert pad.GOAL_YAW_DEG == pytest.approx(math.degrees(checker["yaw_goal_tolerance"]),
                                             abs=1e-3)


def _leg(path, scenario, repeat, rtf, status="SUCCEEDED"):
    cfg_goal = {"e2_dock": (0.38, 0.24)}[scenario]
    rec = {"scenario": scenario, "controller": "FollowPathGoal", "repeat": repeat,
           "status": status, "t_start": 10.0, "t_end": 20.0, "wall_s": 10.0 / rtf,
           "movers_names": [], "movers": [], "cmd": [], "scan_min": [],
           "truth": [[10.0, 0.18, 0.5, -1.57], [20.0, *cfg_goal, math.pi / 2]]}
    path.mkdir(parents=True, exist_ok=True)
    (path / f"{scenario}_FollowPathGoal_{repeat}.json").write_text(json.dumps(rec))


def test_count_and_load_read_cells_in_order_with_backs(tmp_path):
    for tag, rtf in (("a", 1.0), ("b", 0.8), ("c1", 1.0)):
        legs = tmp_path / f"e2_dock_S_{tag}" / "legs"
        _leg(legs, "e2_dock", 0, rtf)
        (legs / "backs.jsonl").write_text(json.dumps({"status": "SUCCEEDED"}) + "\n")
    (tmp_path / "e2_dock_S_x").mkdir()  # 칸 이름 꼴이 아니면 읽지 않는다
    assert pad.count_valid(tmp_path, "e2_dock", "S") == 2
    rows_, backs_ = pad.load(tmp_path)
    assert [r["cell"] for r in rows_[("e2_dock", "S")]] == ["e2_dock_S_a", "e2_dock_S_b",
                                                            "e2_dock_S_c1"]
    assert len(backs_[("e2_dock", "S")]) == 3
    assert rows_[("e2_dock", "S")][0]["end_yaw_err_deg"] == pytest.approx(0.0, abs=1e-6)


def test_a_contact_or_failure_beyond_the_tenth_valid_run_still_stops_s():
    hit = rows(S_STOP + [1.0])
    hit[10]["collisions"] = 1
    r = pad.judge_scene("f_cart", rows(N_STOP), hit, backs(10), backs(11))
    assert r["G1_contact"] is False and r["enough"]
    fail = rows(S_STOP + [1.0])
    fail[10]["ok"] = False
    r = pad.judge_scene("e2_dock", rows(N_STOP), fail, backs(10), backs(11))
    assert r["D1_arrive"] is False
    out = rows(S_STOP + [1.0])
    out[10]["end_err_m"] = 0.09
    assert pad.judge_scene("e2_dock", rows(N_STOP), out, [], [])["s_out_of_goal"] == 1


def test_a_run_without_a_back_record_leaves_b1_undecided():
    r = pad.judge_scene("hall_cart", rows(N_STOP), rows(S_STOP), backs(10), backs(9))
    assert r["B1_back"] is None
    results = [r if x["scene"] == "hall_cart" else x for x in passing()]
    assert pad.verdict(results) == "판정 못 함"
    assert pad.verdict([r, pad.judge_scene("e2_dock", rows(N_STOP), rows(S_STOP), backs(10),
                                           backs(10, fail=1))]) == "S 멈춤"


def test_a_valid_dock_run_without_an_end_pose_does_not_crash_the_judge():
    s = rows(S_STOP)
    s[2]["end_err_m"] = s[2]["end_yaw_err_deg"] = None
    s[2]["ok"] = False
    r = pad.judge_scene("e3_dock", rows(N_STOP), s, backs(10), backs(10))
    assert r["D1_arrive"] is False and pad.verdict([r]) == "S 멈춤"
    n = rows(N_STOP)
    n[0]["end_err_m"] = None
    r = pad.judge_scene("e3_dock", n, rows(S_STOP), backs(10), backs(10))
    assert r["enough"] is False and r["D3_precision"] is None
