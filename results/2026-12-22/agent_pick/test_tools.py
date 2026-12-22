"""판 도구의 셈 시험(ROS 없음): python -m pytest results/2026-12-22/agent_pick/test_tools.py"""
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "agent_gz")]
import caselib  # noqa: E402
import fault_judge as fj  # noqa: E402
import faultlib as fl  # noqa: E402
import layout as boxes_of  # noqa: E402

BOX = [(0.10, -0.1), (0.2, -0.1), (0.2, 0.1), (0.10, 0.1)]  # 로봇(앞 4 cm) 앞의 상자


def boxes(run):
    data = boxes_of.pick(run)
    lx, ly = data["size_m"][:2]
    return {n: [(x - lx / 2, y - ly / 2), (x + lx / 2, y - ly / 2), (x + lx / 2, y + ly / 2), (x - lx / 2, y + ly / 2)] for n, (x, y) in data["boxes"].items()}


def track(points, dt=0.04):
    """[(초, x)]를 잇는 자리 기록(y 0, 방향 0)."""
    out = []
    for (t0, x0), (t1, x1) in zip(points, points[1:], strict=False):
        n = round((t1 - t0) / dt)
        out += [(t0 + k * dt, x0 + (x1 - x0) * k / n, 0.0, 0.0) for k in range(n)]
    return [*out, (points[-1][0], points[-1][1], 0.0, 0.0)]


@pytest.fixture(autouse=True)
def no_walls(monkeypatch):
    monkeypatch.setattr(fl, "STATICS", [])


@pytest.mark.parametrize("name", ["P2", "P5"])
def test_a_case_beside_a_box_moves_with_the_box(name):
    case = caselib.CASES[name]
    for run in (1, 2, 3):
        got = caselib.at_layout(case, boxes(run))
        dx = boxes_of.pick(run)["boxes"][case["anchor"]["box"]][0] - case["anchor"]["x"]
        assert got["pose"] == pytest.approx([case["pose"][0] + dx, *case["pose"][1:]], abs=6e-4)
        assert got["objects"][0]["at"][0] == pytest.approx(case["objects"][0]["at"][0] + dx, abs=6e-4)
        moved = [a["x"] for t, a in got["hand"] if t == "move_to"]
        assert moved == pytest.approx([a["x"] + dx for t, a in case["hand"] if t == "move_to"], abs=6e-4)


def test_a_case_without_an_anchor_stays():
    assert caselib.at_layout(caselib.CASES["P1"], boxes(2)) is caselib.CASES["P1"]


def test_touch_spans_split_only_when_the_robot_really_leaves():
    # 1 s에 닿고, 1 mm만 떨어졌다 다시 닿은 것은 같은 접촉. 1 cm 떨어졌다 다시 닿으면 새 접촉
    tr = track([(0, 0.0), (1, 0.06), (2, 0.06), (2.2, 0.059), (2.4, 0.06), (3, 0.05), (4, 0.05), (5, 0.06), (6, 0.06)])
    spans = fj.touch_spans({"pode1": tr}, {}, {"box": BOX}, "pode1", 0.0, 6.0)["box"]
    assert len(spans) == 2
    assert spans[0] == pytest.approx((1.0, 2.52), abs=0.05) and spans[1] == pytest.approx((5.0, 6.0), abs=0.05)


def test_a_jump_is_not_a_path_through_the_box():
    jump = [(k * 0.04, 0.0 if k < 25 else 0.4, 0.0, 0.0) for k in range(50)]  # 상자 너머로 옮겨짐
    turn = [(k * 0.04, 0.02, 0.0, 0.0 if k < 25 else math.pi) for k in range(50)]  # 제자리에서 방향만 바뀜(돌았다면 뒤 모서리가 닿는다)
    for tr in (jump, turn):
        assert fj.contacts({"pode1": tr}, {}, {"box": BOX}, 0.0, 1.9) == {}


def test_only_a_leg_that_ends_at_the_goal_counts_as_solved(monkeypatch):
    monkeypatch.setitem(fl.NODES, "G", (0.0, -0.2, 0.0))
    monkeypatch.setitem(fl.NODES, "BACK", (0.3, 0.0, 0.0))
    tr = track([(0, 0.0), (2, 0.0), (6, 0.8)])  # 2 s 뒤 목표에서 멀어지며 달린다
    goals = [(0.0, 0.0, -0.2)]
    at = (0.0, 0.0)
    assert fl.solved_at(tr, goals, 0.0, at, 6.0) is None
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "BACK")]) is None  # 후진 다리
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "nowhere")]) is None
    assert fl.solved_at(tr, goals, 0.0, at, 6.0, [(2.1, "G")]) == pytest.approx(2.5, abs=0.06)
    assert fl.solved_at(tr, goals, 1.0, at, 6.0, [(0.9, "G")]) is None  # 막히기 전에 지난 다리


@pytest.mark.parametrize("log, said, bad", [("x", "", False), ("advisor could not start: TimeoutError: mcp", "", True), ("", "ModuleNotFoundError: mcp", True), ("other_node: ImportError: cv2", "", False)])
def test_a_run_whose_agent_did_not_start_is_void(tmp_path, monkeypatch, log, said, bad):
    (tmp_path / "launch.log").write_text(log)
    (tmp_path / "fleet_events.csv").write_text(f't,level,source,code,detail\n1,INFO,pode1,AGENT_DECISION,"fake none {said}"\n')
    monkeypatch.setattr(fj, "arm_of", lambda folder: "hand")
    assert any("did not start" in b for b in fj.agent_check(tmp_path)) is bad
