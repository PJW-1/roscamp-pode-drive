"""phase_split.py의 나누기 시험. ROS 없이 표본 열만 넣는다.
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_phase_split.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import phase_split as ps  # noqa: E402


def _leg():
    # 0.1 s 표본: 1 s 제자리 회전 → 2 s 전진(0.2 m/s) → 0.5 s 멈춤 → 1 s 재개입 회전 → 1.5 s 전진(0.2 m/s) → 끝에서 1 s 회전
    plan = [(10, 0.0, 1.0), (20, 0.2, 0.0), (5, 0.0, 0.0), (10, 0.0, 0.8), (15, 0.2, 0.0), (10, 0.0, 1.0)]
    t, v, w, x, yaw = [0.0], [], [], [0.0], [0.0]
    for n, vv, ww in plan:
        for _ in range(n):
            v.append(vv)
            w.append(ww)
            t.append(t[-1] + 0.1)
            x.append(x[-1] + vv * 0.1)
            yaw.append(yaw[-1] + ww * 0.1)
    v.append(0.0)
    w.append(0.0)
    goal = x[-1]
    return t, v, w, x, [round(goal - p, 9) for p in x], yaw


def test_split_puts_each_part_in_its_phase():
    t, v, w, d_start, d_goal, yaw = _leg()
    r = ps.split(t, v, w, d_start, d_goal, yaw)
    assert math.isclose(r["total_s"], 7.0, abs_tol=1e-6)
    # 출발: 회전 1 s + 0.03 m 벗어날 때까지 0.2 s
    assert math.isclose(r["dep_s"], 1.2, abs_tol=1e-6) and math.isclose(r["dep_rot_s"], 1.0, abs_tol=1e-6)
    assert math.isclose(r["dep_dyaw"], 1.0, abs_tol=1e-6)
    # 가운데: 멈춤 0.5 s, 재개입 1 s, 전진은 goal 0.10 m 앞까지
    assert math.isclose(r["mid_stop_s"], 0.5, abs_tol=1e-6) and math.isclose(r["mid_rot_s"], 1.0, abs_tol=1e-6)
    assert math.isclose(r["mid_fwd_s"], 1.8 + 1.0, abs_tol=1e-6)
    assert math.isclose(r["mid_fwd_v"], 0.2, abs_tol=1e-6)
    # 끝: 남은 0.10 m 전진 0.5 s + 회전 1 s
    assert math.isclose(r["end_s"], 1.5, abs_tol=1e-6) and math.isclose(r["end_rot_s"], 1.0, abs_tol=1e-6)
    assert math.isclose(r["end_move_s"], 0.5, abs_tol=1e-6)
    assert math.isclose(r["dep_s"] + r["mid_s"] + r["end_s"], r["total_s"], abs_tol=1e-6)


def test_leg_that_never_reaches_the_end_zone_has_no_end_phase():
    t, v, w, d_start, d_goal, yaw = _leg()
    r = ps.split(t, v, w, d_start, [d + 1.0 for d in d_goal], yaw)
    assert r["end_s"] == 0.0 and math.isclose(r["dep_s"] + r["mid_s"], r["total_s"], abs_tol=1e-6)


def test_summarize_groups_by_controller_and_direction():
    rows = [{"controller": "A", "leg": "to_e3", **dict.fromkeys(ps.COLS[3:], 1.0)},
            {"controller": "A", "leg": "to_e3", **dict.fromkeys(ps.COLS[3:], 3.0)},
            {"controller": "A", "leg": "to_oout", **dict.fromkeys(ps.COLS[3:], 5.0)}]
    s = ps.summarize(rows)
    assert [(x["leg"], x["n"], x["total_s"]) for x in s] == [("to_e3", 2, 2.0), ("to_oout", 1, 5.0)]
