"""고장 넣기(fault.py) 시험. Isaac과 ROS 없이 돈다."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fault  # noqa: E402

START = (0.64, 0.103, math.pi / 2)


def drive(stops_at=0.0):
    """칸에서 나와 동쪽으로 0.1 m/s로 가다가, 바퀴를 막으면 stops_at s 뒤 선다. (시각, 막음, 옮길 자리, 알릴 자리)들."""
    f, out, x, blocked_at = fault.Fault("P1", START), [], 0.64, None
    for i in range(1000):
        t = round(10.0 + 0.03 * i, 3)
        moving = t > 12.0 and (blocked_at is None or t < blocked_at + stops_at)
        x += 0.003 * moving
        here = f.at or ((0.64, min(0.194, 0.103 + 0.1 * (t - 10.0)), math.pi / 2) if t < 12.0 else (x, 0.194, 0.0))
        blocked, move, tell = f.step(t, here, 0.1 * moving)
        blocked_at = blocked_at if blocked_at is not None or not blocked else t
        out.append((t, blocked, move, tell))
    return f, out


def test_it_waits_for_the_nav2_leg_then_stops_moves_and_tells():
    f, out = drive()
    held = next(r[0] for r in out if r[1])
    moves = [r for r in out if r[2]]
    assert held == pytest.approx(12.0 + 0.5, abs=0.1)  # 동쪽으로 5 cm
    assert len(moves) == 1 and moves[0][0] == pytest.approx(held + 0.5, abs=0.04)
    assert moves[0][2] == pytest.approx((0.606, 0.704, math.radians(-6)))
    tells = [r for r in out if r[3]]
    assert [r[0] - moves[0][0] for r in tells] == pytest.approx([0.0, 0.5, 1.0], abs=0.04)
    assert all(r[3] == pytest.approx((0.651, 0.714, math.radians(-6))) for r in tells)
    last = max(r[0] for r in out if r[1])
    assert last - moves[0][0] == pytest.approx(2.0, abs=0.04)
    assert all(r[1] for r in out if held <= r[0] <= last)  # 그동안 내내 막는다
    r = f.record()
    assert r["case"] == "P1" and r["placed_at"] == moves[0][0] and r["released_at"] == pytest.approx(last, abs=0.04)


def test_it_does_not_move_a_robot_that_still_rolls():
    _, out = drive(stops_at=0.8)
    held = next(r[0] for r in out if r[1])
    assert next(r[0] for r in out if r[2]) == pytest.approx(held + 0.8, abs=0.04)


def test_nothing_happens_in_the_bay():
    f = fault.Fault("P1", START)
    assert all(f.step(0.03 * i, START, 0.1) == (False, None, None) for i in range(200))
    assert f.record()["placed_at"] is None


def test_the_hand_plan_is_the_one_from_agent_pick():
    assert fault.hand("P1", "pode1") == {"pode1": [["back_up", {"distance_m": 0.12}], ["relocalize", {}], ["back_up", {"distance_m": 0.08}]]}
