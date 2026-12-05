"""nav_bench/backup_report: 합성 판 기록으로 후진 구간 수 · 거리 · 몸 거리를 본다(ROS 없음)."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "nav_bench"))

import backup_report as br  # noqa: E402
import movers as mv  # noqa: E402

BODY = [(0.04, 0.05), (-0.07, 0.05), (-0.07, -0.05), (0.04, -0.05)]
WALL_BEHIND = mv.rect(0.0, 0.0, 0.10, 1.0)  # 서쪽 벽, 동쪽 면 x = 0.10
CFG = {"movers": {}, "collision_m": 0.005, "arrive_m": 0.10, "goal": {"x": 1.0, "y": 0.5}}


def _rec(xs_by_t, vx_by_t, status="ABORTED"):
    """동쪽을 보는 로봇(y 0.5): 시각별 x와 명령 vx."""
    return {"scenario": "s", "status": status, "t_start": 0.0, "t_end": 10.0,
            "truth": [[t, x, 0.5, 0.0] for t, x in xs_by_t],
            "cmd": [[t, vx, 0.0] for t, vx in vx_by_t], "movers": [], "movers_names": []}


def test_segments_join_short_gaps_and_split_long_ones():
    cmd = [[0.0, 0.1, 0], [1.0, -0.05, 0], [1.1, -0.05, 0], [1.5, -0.05, 0], [3.0, -0.05, 0],
           [3.1, 0.0, 0]]
    assert br.segments(cmd) == [(1.0, 1.5), (3.0, 3.0)]


def test_a_creep_below_the_threshold_is_not_a_back_up():
    assert br.segments([[0.0, -0.005, 0], [0.1, -0.009, 0]]) == []


def test_backward_distance_counts_only_motion_against_the_heading():
    truth = [[0.0, 0.5, 0.5, 0.0], [1.0, 0.45, 0.5, 0.0], [2.0, 0.40, 0.5, 0.0],
             [3.0, 0.43, 0.5, 0.0]]
    assert br.backward_m(truth, 0.0, 3.0) == pytest.approx(0.10)


def test_one_back_up_towards_a_wall_is_measured():
    # 2 s 동안 0.05 m/s로 0.10 m 뒤로: x 0.30 → 0.20, 몸 뒤끝은 0.23 → 0.13(벽 면 0.10)
    xs = [(k * 0.1, 0.30 if k <= 20 else max(0.20, 0.30 - 0.005 * (k - 20))) for k in range(100)]
    vx = [(k * 0.1, -0.05 if 20 <= k < 40 else 0.0) for k in range(100)]
    row = br.leg_row(_rec(xs, vx), CFG, BODY, [WALL_BEHIND])
    assert row["backups"] == 1
    assert row["back_m"] == pytest.approx(0.10, abs=1e-6)
    assert row["max_back_m"] == pytest.approx(0.10, abs=1e-6)
    assert row["closer_m"] == pytest.approx(0.10, abs=1e-6)  # 뒤 벽에 0.10 m 다가갔다
    assert row["body_min_back_m"] == pytest.approx(0.03, abs=1e-6)
    assert row["contacts_back"] == 0 and row["collisions"] == 0
    assert row["max_disp_m"] == pytest.approx(0.10, abs=1e-6)
    assert row["ok"] is False


def test_a_back_up_into_the_wall_is_a_contact():
    xs = [(k * 0.1, 0.30 if k <= 20 else max(0.165, 0.30 - 0.005 * (k - 20))) for k in range(100)]
    vx = [(k * 0.1, -0.05 if 20 <= k < 50 else 0.0) for k in range(100)]
    row = br.leg_row(_rec(xs, vx), CFG, BODY, [WALL_BEHIND])
    assert row["contacts_back"] == 1 and row["collisions"] == 1


def test_no_back_up_gives_zeros():
    xs = [(k * 0.1, 0.30) for k in range(10)]
    row = br.leg_row(_rec(xs, [(0.0, 0.0)]), CFG, BODY, [WALL_BEHIND])
    assert (row["backups"], row["back_m"], row["closer_m"]) == (0, 0.0, 0.0)
    assert row["body_min_back_m"] is None and row["max_disp_m"] == 0.0


def test_the_command_line_reads_a_legs_folder(tmp_path):
    cfg = tmp_path / "s.yaml"
    cfg.write_text("movers: {}\nscenarios: {s: []}\ncollision_m: 0.005\narrive_m: 0.1\n"
                   "goal: {x: 1.0, y: 0.5}\n", encoding="utf-8")
    legs = tmp_path / "legs"
    legs.mkdir()
    xs = [(k * 0.1, 0.5 - (0.005 * (k - 10) if 10 < k <= 30 else (0.1 if k > 30 else 0)))
          for k in range(60)]
    vx = [(k * 0.1, -0.05 if 10 <= k < 30 else 0.0) for k in range(60)]
    (legs / "a.json").write_text(json.dumps(_rec(xs, vx)), encoding="utf-8")
    out = tmp_path / "b.csv"
    rows = br.main(["--config", str(cfg), "--legs", str(legs), "--out", str(out)])
    assert [r["backups"] for r in rows] == [1]
    assert math.isclose(rows[0]["back_m"], 0.10, abs_tol=1e-6)
    assert out.read_text(encoding="utf-8").splitlines()[0].split(",") == list(br.COLUMNS)
