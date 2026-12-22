"""관제 이동 판정과 배치 v7 경기장 시험. Isaac과 ROS 없이 돈다."""

import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import arena_map  # noqa: E402
import bridge_math as bm  # noqa: E402
import fleet_check as fc  # noqa: E402

BOXES = arena_map.boxes("v7")
SHAPE = fc.footprint()
START, GOAL = (0.64, 0.103, math.pi / 2), (1.66, 0.15, 0.0)


def order(t, goal_id, *nodes, robot="pode1"):
    base = [{"end_node": n, "x": x, "y": y, "yaw": yaw} for n, (x, y, yaw) in nodes]
    return json.dumps({"t": t, "out": "MoveOrderCmd", "robot": robot, "goal_id": goal_id, "base": base})


def ended(t, goal_id, success, reason="", robot="pode1"):
    return json.dumps({"t": t, "in": "on_move_result", "args": [robot, goal_id, success, reason, 2]})


def run(end=GOAL, t1=20.0, wheels=1.0):
    """시작 자리에서 end까지 곧게 가고 1 s 더 남긴 33 Hz 기록(경기장 물체와 상관없는 가짜). wheels는 바퀴가 간 비율."""
    n = round((t1 - 5.0) / 0.03)
    rows = []
    for i in range(n + 34):
        k = min(1.0, i / n)
        x, y = START[0] + (end[0] - START[0]) * max(0, k - 0.2) / 0.8, START[1] + (end[1] - START[1]) * min(1, 5 * k)
        rows.append((5.0 + 0.03 * i, x, y, 0.0, wheels * x, wheels * y))
    return rows


def watched(t0=0.0, t1=25.0, **other):
    return [{"t": t0 + 0.2 * i, "topics": {**fc.PUBLISHERS, **other}} for i in range(round((t1 - t0) / 0.2))]


READY = {"wall": 100.0, "name": "wait_ready-5", "code": 0}
END_WALL = 130.0


def judge(move=None, truth=None, real_time=0.99, topics=None, exits=(READY,), end_wall=END_WALL):
    return fc.judge(MOVE if move is None else move, run() if truth is None else truth, real_time, SHAPE, BOXES,
                    watched() if topics is None else topics, list(exits), end_wall)


MOVE = fc.first_move([order(6.0, 2, ("E-3", (0.64, 0.24, 1.57)), ("Q2", GOAL)), ended(20.0, 2, True)])


def test_boxes_are_the_map():
    assert BOXES["wall_west"][2] == 0.0 and BOXES["wall_east"][0] == 1.98
    assert BOXES["wall_south"][3] == 0.0 and BOXES["wall_north"][1] == 0.98
    assert BOXES["shelf_1"][:4] == (0.654, 0.754, 1.574, 0.794)
    assert len(BOXES) == 9
    assert min(b[4] for b in BOXES.values()) > 0.028 + bm.LIDAR_IN_BASE[2]  # 라이다가 다 본다


def test_wheels_are_the_gazebo_wheels():
    """pode_model.real_wheels가 만드는 원통과 같은 자리 · 크기. 제조사 URDF의 값만 넣은 짧은 URDF로 본다."""
    import xml.etree.ElementTree as ET

    from fleet_gz_sim import pode_model as pm

    def wheel(name, side):
        return (f'<link name="{name}"><collision><origin xyz="0 {side * 0.008} 0"/><geometry><sphere radius="0.028"/>'
                f'</geometry></collision></link><joint name="{name}_joint"><child link="{name}"/>'
                f'<origin xyz="0 {side * bm.WHEEL_JOINT_Y} 0"/></joint>')

    root = ET.fromstring(pm.real_wheels(f"<robot>{wheel('l_wheel', 1)}{wheel('r_wheel', -1)}<gazebo><wheel_separation>"
                                        f"{bm.WHEEL_SEPARATION}</wheel_separation></gazebo></robot>"))
    for name, side in (("l_wheel", 1), ("r_wheel", -1)):
        link = next(x for x in root.iter("link") if x.get("name") == name)
        gazebo = [(float(c.find("geometry/cylinder").get("radius")), float(c.find("geometry/cylinder").get("length")),
                   side * float(c.find("origin").get("xyz").split()[1])) for c in link.findall("collision")]
        assert sorted(gazebo) == [pytest.approx(v, abs=1e-6) for v in sorted(bm.wheel_cylinders().values())]


def test_first_move_reads_the_last_base_point():
    assert MOVE == dict(sent_t=6.0, done_t=20.0, success=True, reason="", goal=GOAL, stops=["Q2"])


def test_first_move_skips_other_robots_and_replaced_goals():
    lines = [order(1.0, 1, ("P", (0, 0, 0)), robot="pode2"), ended(2.0, 1, False, "NAV_ABORTED", robot="pode2"),
             order(6.0, 2, ("E-3", (0.64, 0.24, 1.57))), order(8.0, 3, ("Q2", GOAL)),
             ended(8.1, 2, False, "SUPERSEDED"), ended(20.0, 3, True), ended(30.0, 4, False, "NAV_ABORTED")]
    move = fc.first_move(lines)
    assert (move["sent_t"], move["done_t"], move["success"], move["goal"]) == (6.0, 20.0, True, GOAL)
    assert "done_t" not in fc.first_move([*lines[:5], '{"t": 9.0, "in": "on_mo'])


def test_first_failure_is_the_result_even_if_a_retry_works():
    lines = [order(6.0, 2, ("Q2", GOAL)), ended(7.0, 2, False, "NAV_ABORTED"), order(9.0, 3, ("Q2", GOAL)), ended(20.0, 3, True)]
    assert fc.first_move(lines)["success"] is False
    rejected = json.dumps({"t": 7.0, "in": "on_goal_rejected", "args": ["pode1", 2]})
    assert fc.first_move([lines[0], rejected, lines[3]])["success"] is False


def test_gap():
    square = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert fc.gap(square, [(1.3, 0.2), (2, 0.2), (2, 0.8), (1.3, 0.8)]) == pytest.approx(0.3)
    assert fc.gap(square, [(1.3, 1.4), (2, 1.4), (2, 2)]) == pytest.approx(0.5)
    assert fc.gap(square, [(0.4, -1), (0.6, -1), (0.6, 2), (0.4, 2)]) == 0.0  # 꼭짓점 없이 겹침
    assert fc.gap(square, [(0.4, 0.4), (0.6, 0.4), (0.5, 0.6)]) == 0.0  # 안에 들어 있음


def test_judge_passes_a_clean_run():
    out = judge()
    assert out["checks"] == dict.fromkeys(out["checks"], True) and out["verdict"] == "PASS"
    assert out["sim_s"] == 14.0 and out["goal_error_m"] == pytest.approx(0.0)
    assert out["min_gap_m"] == pytest.approx(0.64 - 0.076 - 0.52)  # 이 가짜 길은 시작 때 동쪽을 봐서 뒤가 칸막이 쪽이다


def moved_row(t, **to):
    """시각 t에 가장 가까운 줄만 다른 자리로 옮긴 기록."""
    rows = run()
    i = min(range(len(rows)), key=lambda i: abs(rows[i][0] - t))
    rows[i] = (rows[i][0], to["x"], to["y"], 0.0, *rows[i][4:])
    return rows


@pytest.mark.parametrize("change, broken", [
    (dict(move={**MOVE, "success": False}), "result"),
    (dict(truth=run((1.66, 0.24, 0.0))), "goal"),
    (dict(truth=moved_row(15.0, x=1.12, y=0.30)), None),
    (dict(truth=moved_row(15.0, x=0.90, y=0.31)), "no contact"),
    (dict(real_time=0.94), "real time"),
    (dict(truth=[r for r in run() if not 10 < r[0] < 10.2]), "truth is whole"),
    # 이동을 낸 뒤 참 자세가 늦게 시작함: 앞 구간을 모른다
    (dict(move={**MOVE, "sent_t": 4.5}), ["really moved", "goal", "time", "only our publishers", "truth is whole"]),
    # 결과 뒤의 줄이 없음: 끝 자리를 확정할 수 없다
    (dict(truth=[r for r in run() if r[0] < 19.99]), ["really moved", "goal", "time", "only our publishers", "truth is whole"]),
    # 바퀴는 거의 안 돌았는데 몸만 옮겨짐
    (dict(truth=run(wheels=0.1)), "really moved"),
    (dict(topics=watched(**{"/pode1/cmd_vel": [*fc.PUBLISHERS["/pode1/cmd_vel"], "/teleop"]})), "only our publishers"),
    (dict(topics=[*watched(t1=10.0), *watched(t0=10.0, t1=10.2, **{"/clock": ["/other"]}), *watched(t0=10.2)]), "only our publishers"),
    (dict(topics=watched(t1=15.0)), "only our publishers"),
    (dict(topics=[]), "only our publishers"),
    (dict(exits=[READY, {"wall": 120.0, "name": "scan_filter-2", "code": -11}]), "no node died"),
    (dict(exits=[READY, {"wall": 120.0, "name": "scan_filter-2", "code": 0}]), "no node died"),
    (dict(exits=[]), "no node died"),
    (dict(end_wall=None), "no node died"),
])
def test_judge_finds_each_fault(change, broken):
    checks = judge(**change)["checks"]
    want = broken if isinstance(broken, list) else [broken] if broken else []
    assert {k for k, ok in checks.items() if not ok} == set(want)


def test_time_limit():
    truth = [(round(0.03 * i, 2), 0.64, 0.103, 0.0, 0.0, 0.0) for i in range(2800)]
    assert not judge({**MOVE, "sent_t": 6.0, "done_t": 66.1}, truth)["checks"]["time"]
    assert judge({**MOVE, "sent_t": 6.0, "done_t": 65.9}, truth)["checks"]["time"]


def test_a_robot_that_starts_on_the_goal_fails():
    rows = [(5.0 + 0.03 * i, *GOAL, 0.0, 0.0) for i in range(540)]
    out = judge(truth=rows)
    assert [k for k, ok in out["checks"].items() if not ok] == ["really moved"]


def test_goal_error_is_the_worse_neighbour():
    move = {**MOVE, "done_t": 19.99}
    rows = [(19.98, 1.60, 0.15, 0.0, 0.0, 0.0), (20.01, 1.56, 0.15, 0.0, 0.0, 0.0)]
    out = judge(move, [r for r in run() if r[0] < 19.97] + rows)
    assert out["goal_error_m"] == pytest.approx(0.10) and not out["checks"]["goal"]


def test_a_crash_after_the_move_is_only_recorded():
    crash = {"wall": 131.0, "name": "component_container_isolated-1", "code": -6}
    out = judge(exits=[READY, crash])
    assert out["verdict"] == "PASS" and out["died_after"] == [crash]


def test_judge_fails_without_any_data():
    out = fc.judge({}, [], 0.0, SHAPE, BOXES, [], [], None)
    assert out["verdict"] == "FAIL" and not any(out["checks"].values())
