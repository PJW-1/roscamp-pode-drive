import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_cause as vc  # noqa: E402

CTL = "FollowPathMPPI_G_settle_A3"
REAL = Path.home() / "gz_runs/mppi_v2_2026-12-09/sim/V4s_two/legs/v4s_two_FollowPathMPPI_G_settle_A3_8.json"


def _rec(cmd, compute_t, **kw):
    rec = {"controller": CTL, "cmd": cmd, "compute": [[t, CTL, 1.0] for t in compute_t],
           "truth": [[0.0, 0.0, 0.0, 0.0], [100.0, 0.0, 0.0, 0.0]], "kept": [], "plans": [],
           "goal": {"x": 5.0, "y": 0.0, "yaw_deg": 0}, "t_start": 0.0, "t_end": 10.0,
           "wall_t0": 1.7e9, "wall_t1": 1.7e9 + 10, "status": "SUCCEEDED", "repeat": 0, "scenario": "s"}
    rec.update(kw)
    return rec


# (a) 명령 출처와 한 주기 끼어듦
def test_cmd_sources():
    cmd = [[0.00, 0.1, 0.0],    # mppi
           [0.05, 0.0, 0.3],    # rot 한 주기, 앞뒤 mppi → 끼어듦
           [0.10, 0.0, 0.2],    # mppi, 제자리 회전
           [0.15, 0.0, 0.3],    # rot 조각 둘 (0.15 ~ 0.20)
           [0.20, 0.0, 0.3],
           [0.25, 0.1, 0.0],    # mppi
           [0.30, 0.0, 0.01],   # rot이지만 |w| < 0.02, 한 주기, 앞 mppi · 뒤 zero
           [0.35, 0.0, 0.0]]    # zero
    rec = _rec(cmd, [0.00, 0.10, 0.25])
    s = vc.cmd_sources(rec)
    assert s["spot_shim"] == 3
    assert s["spot_mppi"] == 1
    assert s["rot_eps"] == 3
    assert s["rot_single"] == 2
    assert s["interject"] == 1


def test_cmd_sources_rpp_none():
    rec = _rec([[0.0, 0.0, 0.3]], [], controller="FollowPathGoal")
    assert vc.cmd_sources(rec) is None
    row = vc.leg_row(rec, "c", None)
    assert vc._src_cells(row["src"]) == [vc.NA] * 3


# (b) shim 각도 구간
def test_band_counts():
    assert vc.band_counts([0.15, 0.16, 0.20, 0.21, 0.25, 0.26, 0.3925, 0.4, 0.0]) == {
        "le_0.15": 2, "0.15_0.20": 2, "0.20_0.25": 2, "0.25_0.3925": 2, "gt_0.3925": 1}


def test_shim_angles_skip_goal():
    straight = [[0.0, 0.0], [0.1, 0.0], [0.2, 0.0], [0.3, 0.0]]
    side = [[0.0, 0.0], [0.0, 0.2], [0.0, 0.4]]
    rec = _rec([], [], kept=[[1.0, straight], [2.0, side]])
    a = vc.shim_angles(rec)
    assert a == pytest.approx([0.0, 1.5707963], abs=1e-6)
    rec["goal"] = {"x": 0.0, "y": 0.02, "yaw_deg": 0}
    assert vc.shim_angles(rec) == []


# (c) keeper 판단 나누기와 까닭
def _d(verdict, took_new, why=None):
    d = {"verdict": verdict, "took_new": took_new, "had_kept": True, "new_m": 1.0, "old_m": 1.2}
    if why:
        d["why"] = why
    return json.dumps(d)


def test_split_and_reasons():
    msgs = [(4.0, _d("keep", False)),                 # 앞 판
            (10.0, _d("fresh", True, "no_kept")),     # 판 첫 판단 → 빼기
            (11.0, _d("same", True)),                 # same → 빼기
            (12.0, _d("blocked", True, "the kept route is blocked at (1.0, 0.5) cost 254")),
            (13.0, _d("abort", False, "planner_down")),
            (14.0, _d("fresh", True, "no_kept")),     # 앞이 abort → 지킨 길 지움
            (15.0, _d("off", True)),                  # 그 밖
            (16.0, _d("fresh", True, "no_kept")),     # 앞이 off → 그 밖
            (25.0, _d("blocked", True))]              # 뒤 판
    decs = vc.parse_decisions(msgs)
    rec = _rec([], [], t_start=10.0, t_end=20.0)
    t0, t1 = vc.leg_window(rec, decs)
    assert (t0, t1) == (10.0, 20.0)
    leg = vc.split_decisions(decs, t0, t1)
    assert len(leg) == 7
    k = vc.keeper_leg(leg)
    assert k["switch"] == 4
    assert k["blocked"] == 1
    assert k["cleared"] == 1
    assert k["other"] == 2
    assert k["other_detail"] == {"off": 1, "fresh/no_kept": 1}
    assert k["abort"] == 1


def test_window_wall_clock():
    rec = _rec([], [], wall_t0=1.7e9, wall_t1=1.7e9 + 5)
    decs = vc.parse_decisions([(1.7e9 + 1, _d("fresh", True, "no_kept"))])
    assert vc.leg_window(rec, decs) == (1.7e9, 1.7e9 + 5)


def test_no_topic_is_none(tmp_path):
    (tmp_path / "metadata.yaml").write_text("      - topic_metadata:\n          name: /pode1/cmd_vel\n")
    assert vc.read_bag_decisions(tmp_path) is None
    assert vc.read_bag_decisions(tmp_path / "missing") is None
    row = vc.leg_row(_rec([], []), "c", None)
    assert vc._keep_cells(row["keeper"])[0] == vc.NONE


# (d) 통로
MID = [[0.5, 0.6], [1.0, 0.55], [1.5, 0.58], [1.7, 0.55]]
SOUTH = [[0.5, 0.6], [1.0, 0.3], [1.5, 0.3], [1.7, 0.55]]


def test_lane():
    assert vc.lane(MID) == "가운데"
    assert vc.lane(SOUTH) == "남쪽"
    assert vc.lane([[0.5, 0.0], [1.7, 0.0]]) is None


def test_lane_switch_count():
    kept = [(9.9, MID), (12.0, SOUTH), (14.0, SOUTH)]
    decs = vc.parse_decisions([(9.9, _d("fresh", True, "no_kept")),
                               (12.0, _d("blocked", True)),
                               (14.0, _d("shorter", True))])
    k = vc.keeper_leg(decs, kept)
    assert k["switch"] == 2
    assert k["lane_switch"] == 1


# 실제 A3 판 8
@pytest.mark.skipif(not REAL.is_file(), reason="원자료 없음")
def test_real_a3_8():
    rec = json.loads(REAL.read_text())
    s = vc.cmd_sources(rec)
    assert s["labels"] == {"mppi": 1432, "rot": 199, "zero": 6}
    assert s["rot_eps"] == 34
    assert s["rot_single"] == 29
    a = vc.shim_angles(rec, rec["t_start"] + 11, rec["t_start"] + 77)
    assert len(a) == 59
    b = vc.band_counts(a)
    assert b["le_0.15"] + b["0.15_0.20"] + b["0.20_0.25"] == 31
    assert b["0.25_0.3925"] == 27
    assert b["gt_0.3925"] == 1


def test_an_error_before_fresh_is_not_a_planner_failure():
    msgs = [(10.0, _d("fresh", True, "no_kept")),
            (11.0, _d("error", False, "IndexError")),
            (12.0, _d("fresh", True, "no_kept"))]   # 앞이 error → 그 밖(앞 계획 요청 실패가 아님)
    k = vc.keeper_leg(vc.parse_decisions(msgs))
    assert k["cleared"] == 0 and k["other"] == 1 and k["other_detail"] == {"fresh/no_kept": 1}
