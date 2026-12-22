"""막힘 풀기 판정과 상자 인자 시험. Isaac과 ROS 없이 돈다."""

import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import agent_check as ac  # noqa: E402
import arena_map  # noqa: E402
import bridge_math as bm  # noqa: E402
import fleet_check as fc  # noqa: E402

GATE = {"west": (0.48, 0.20, 0.57, 0.34, 0.25), "east": (0.71, 0.20, 0.80, 0.34, 0.25)}
P3, STUCK, Q2 = (0.64, 0.103, math.pi / 2), (0.64, 0.19), (1.66, 0.15)


def out(t, code, detail="", robot="pode1"):
    return {"t": t, "out": "EventOut", "code": code, "detail": detail, "robot": robot}


def sent(t, goal_id=1, node="Q2", xy=Q2):
    return {"t": t, "out": "MoveOrderCmd", "robot": "pode1", "goal_id": goal_id,
            "base": [{"end_node": node, "x": xy[0], "y": xy[1], "yaw": 0.0}]}


AGENT = [out(12.0, "AGENT_TRIGGER", "plan_fail: NAV_ABORTED at (0.640, 0.190)"),
         out(12.5, "AGENT_DECISION", "fake back_up {'distance_m': 0.06} in 0.02 s, calls 1"),
         out(12.5, "AGENT_ACT", "fake back_up {'distance_m': 0.06}")]
SOLVED = out(19.0, "AGENT_SOLVED", "back_up (fake) after 1 tries in 7.0 s")


def run(leave=15.0, end=30.0):
    """P-3에서 나와 (0.64, 0.19)에서 서고, leave에 6 cm 물러난 뒤 동쪽으로 0.1 m/s로 가는 33 Hz 기록."""
    rows, t = [], 5.0
    while t < end:
        if t < 10.0:
            x, y, yaw = P3
        elif t < 11.0:
            x, y, yaw = 0.64, 0.103 + 0.087 * (t - 10.0), math.pi / 2
        elif t < leave:
            x, y, yaw = *STUCK, math.pi / 2
        elif t < leave + 1.0:
            x, y, yaw = 0.64, 0.19 - 0.06 * (t - leave), math.pi / 2
        else:
            x, y, yaw = min(1.66, 0.64 + 0.1 * (t - leave - 1.0)), 0.13, 0.0
        rows.append((round(t, 3), x, y, yaw))
        t += 0.03
    return rows


def watched(t0=0.0, t1=40.0):
    return [{"t": t0 + 0.2 * i, "topics": dict(fc.PUBLISHERS)} for i in range(round((t1 - t0) / 0.2))]


READY = {"wall": 100.0, "name": "wait_ready-5", "code": 0}


def judge(lines=None, truth=None, real_time=0.99, topics=None, exits=(READY,), end_wall=130.0, ended=True,
          scene=GATE, **more):
    lines = [sent(10.0), *AGENT, SOLVED] if lines is None else lines
    truth = run() if truth is None else truth
    t = truth[-1][0]
    if ended:  # 참 자세의 끝에 W_F에 닿음
        lines = [*lines, sent(t - 1.0, 7, "W_F", (1.82, 0.475)),
                 {"t": t, "in": "on_move_result", "args": ["pode1", 7, True, "", 1]}]
    return ac.judge(lines, truth, real_time,
                    fc.footprint(), arena_map.boxes("v7"), scene, watched() if topics is None else topics, list(exits), end_wall, **more)


# ---- 막힘 ----
def test_stuck_is_the_first_full_second_of_standing_after_the_first_order():
    t, at = ac.stuck(run(), 10.0, GATE)
    assert t == pytest.approx(11.0, abs=0.12) and at == pytest.approx(STUCK, abs=0.011)


def test_waiting_in_the_bay_is_not_stuck():
    assert ac.stuck([(5.0 + 0.03 * i, *P3) for i in range(600)], 10.0, GATE) is None


def test_a_slow_turn_or_crawl_is_not_stuck():
    turning = [(10.0 + 0.03 * i, 0.64, 0.19, 0.06 * 0.03 * i) for i in range(300)]
    crawling = [(10.0 + 0.03 * i, 0.64 + 0.012 * 0.03 * i, 0.19, 0.0) for i in range(300)]
    start = [(9.0, *P3)]
    assert ac.stuck(start + turning, 9.0, GATE) is None and ac.stuck(start + crawling, 9.0, GATE) is None


def test_standing_away_from_the_boxes_is_not_stuck():
    rows = [(10.0, *P3)] + [(10.0 + 0.03 * i, 1.66, 0.15, 0.0) for i in range(1, 300)]
    assert ac.stuck(rows, 10.0, GATE) is None


# ---- 풀림 ----
def test_solved_needs_distance_and_getting_nearer_to_the_goal():
    goals = [(10.0, *Q2)]
    # 0.25 m 벗어남: 옆으로 0.243 m 간 때(아래로 0.06 m)
    assert ac.solved(run(), goals, 11.0, STUCK) == pytest.approx(16.0 + 2.43, abs=0.05)
    away = [(11.0 + 0.1 * i, 0.64 - 0.01 * i, 0.19, 0.0) for i in range(60)]
    assert ac.solved(away, goals, 11.0, STUCK) is None


def test_solved_by_reaching_the_goal_nearby():
    rows = [(11.0 + 0.1 * i, 0.64 + 0.01 * i, 0.19, 0.0) for i in range(10)]
    assert ac.solved(rows, [(10.0, 0.805, 0.19)], 11.0, STUCK) == pytest.approx(11.7)


def test_the_agents_own_point_is_not_a_goal():
    point = {"t": 12.5, "out": "MoveCmd", "robot": "pode1", "goal_id": 2, "target_id": "AGENT", "x": 0.3, "y": 0.2, "yaw": 0.0}
    assert ac.goals([sent(10.0), point, sent(18.0, 3, "W_F", (1.82, 0.475))]) == [(10.0, *Q2), (18.0, 1.82, 0.475)]


# ---- 누가 풀었나 ----
MISFIT = out(12.4, "AGENT_ACT", "memory move_to does not fit now: {'x': 0.5} is too close")
DETOUR = [AGENT[0], out(12.5, "AGENT_ACT", "llm detour {}"), out(12.5, "ZONE_MARKED_BLOCKED"), out(12.6, "REROUTE")]


@pytest.mark.parametrize("events, who", [
    ([*AGENT, SOLVED], "agent"),
    ([*AGENT, out(18.0, "AGENT_SOLVED")], "agent"),  # 관제가 우리보다 먼저 풀림으로 적음
    (AGENT, "agent"),  # 확인하는 사이에 풀림
    ([*AGENT, out(14.0, "AGENT_HANDOFF", "tries: 3 tries"), out(15.0, "GOAL_RETRY")], "rule"),
    ([*AGENT, out(14.0, "AGENT_RELEASED")], "robot"),
    (AGENT[:1] + [out(17.9, "AGENT_HANDOFF", "timeout: ")], "rule"),
    (AGENT[:1], "robot"),  # 맡았지만 아무것도 하지 않았는데 풀림
    ([out(12.0, "GOAL_RETRY")], "rule"),
    ([out(12.0, "ZONE_GRANTED")], "robot"),
    ([out(12.0, "GOAL_RETRY", robot="pode2")], "robot"),
    ([*AGENT, out(25.0, "AGENT_HANDOFF")], "agent"),  # 풀린 뒤의 일은 보지 않는다
    # 룰이 먼저 손댔어도 마지막으로 맡아 움직인 것이 에이전트면 에이전트
    ([out(11.5, "GOAL_RETRY"), *AGENT], "agent"),
    # 기억 속 방법이 맞지 않아 쓰지 않은 것은 행동이 아니다
    ([AGENT[0], MISFIT], "robot"),
    ([out(11.5, "GOAL_RETRY"), AGENT[0], MISFIT], "rule"),
    (DETOUR, "agent"),  # detour는 룰의 막힘 표시와 다른 길 찾기를 부른다
    ([*DETOUR, out(14.0, "AGENT_HANDOFF"), out(14.5, "REROUTE")], "rule"),
    ([out(10.8, "AGENT_TRIGGER"), *DETOUR[1:]], "agent"),  # 막힌 때(11.0)보다 먼저 맡음
    ([out(10.8, "AGENT_TRIGGER"), out(10.9, "AGENT_HANDOFF"), out(12.6, "REROUTE")], "rule"),
    ([out(10.5, "GOAL_RETRY")], "robot"),  # 막히기 전에 룰이 한 일은 푼 것이 아니다
    # 실행하지 못했거나 풀지 못한 시도(AGENT_RETRY)는 다음 호출이 있을 때까지 세지 않는다
    ([*AGENT, out(12.6, "AGENT_RETRY")], "robot"),
    ([out(11.5, "GOAL_RETRY"), *AGENT, out(12.6, "AGENT_RETRY")], "rule"),
    ([*AGENT, out(12.6, "AGENT_RETRY"), out(14.0, "AGENT_ACT", "fake wait {'seconds': 5}")], "agent"),
])
def test_who_solved(events, who):
    assert ac.solver(events, 11.0, 18.5) == who


def test_accepted_tools_are_counted_with_their_source():
    assert ac.tools(AGENT) == [{"t": 12.5, "source": "fake", "tool": "back_up", "args": "{'distance_m': 0.06}"}]


def test_the_result_names_the_tool_that_solved_it():
    assert judge()["solved_tool"] == "back_up"
    assert judge([sent(10.0), MISFIT, *DETOUR])["solved_tool"] == "detour"
    assert judge([sent(10.0), *AGENT, *DETOUR])["solved_tool"] == "detour"  # 마지막 것
    assert judge([sent(10.0), *AGENT, out(14.0, "AGENT_HANDOFF"), out(14.0, "GOAL_RETRY")])["solved_tool"] is None


def test_a_moving_tool_shows_how_far_the_robot_went():
    """관제가 원래 길을 다시 보내기 전까지 움직인 거리. 기다리기는 0에 가깝다."""
    lines = [sent(10.0), *AGENT, sent(16.0, 2)]
    lines[3] = {**lines[3], "t": 14.9}
    assert judge(lines)["tools"][0]["moved_m"] == pytest.approx(0.06, abs=0.003)
    assert judge([sent(10.0), *AGENT, sent(14.0, 2)])["tools"][0]["moved_m"] == pytest.approx(0.0, abs=1e-6)


# ---- 판정 ----
def test_a_good_run_passes_and_a_fake_model_does_not_count():
    r = judge()
    assert r["checks"] == dict.fromkeys(r["checks"], True) and r["verdict"] == "PASS"
    assert r["solved_by"] == "agent" and r["solve_s"] == pytest.approx(7.4, abs=0.2)
    assert r["counts_as_agent_result"] is False
    real = [json.loads(json.dumps(e).replace("fake", "llm")) for e in AGENT]
    assert judge([sent(10.0), *real, SOLVED])["counts_as_agent_result"] is True
    assert judge([sent(10.0), *real, *AGENT, SOLVED])["counts_as_agent_result"] is False  # 섞이면 세지 않는다


@pytest.mark.parametrize("change, broken", [
    (dict(truth=[(5.0 + 0.03 * i, min(1.5, 0.64 + 0.003 * max(0, i - 170)), 0.103, 0.0) for i in range(800)]),
     ["stuck", "solved in 120 s", "agent solved"]),
    (dict(lines=[sent(10.0), out(12.0, "GOAL_RETRY")]), ["agent tool accepted", "agent solved"]),
    (dict(lines=[sent(10.0), *AGENT, out(14.0, "AGENT_HANDOFF"), out(14.0, "GOAL_RETRY")]), ["agent solved"]),
    (dict(truth=run(leave=135.0, end=145.0), topics=watched(t1=150.0)), ["solved in 120 s", "agent solved"]),
    (dict(real_time=0.94), ["real time"]),
    (dict(ended=False), ["the end is recorded"]),
    (dict(truth=[r for r in run() if not 20 < r[0] < 20.2]), ["truth is whole"]),
    (dict(topics=watched(t1=15.0)), ["only our publishers"]),
    (dict(exits=[READY, {"wall": 120.0, "name": "fleet_manager_node-9", "code": 1}]), ["no node died"]),
])
def test_judge_finds_each_fault(change, broken):
    r = judge(**change)
    assert [k for k, ok in r["checks"].items() if not ok] == broken and r["verdict"] == "FAIL"


def test_touching_a_box_is_a_contact():
    rows = run()
    i = next(i for i, r in enumerate(rows) if r[0] > 13)
    rows[i] = (rows[i][0], 0.66, 0.19, math.pi / 2)  # 동쪽 상자에 6 mm 들어감
    r = judge(truth=rows)
    assert not r["checks"]["no contact"] and r["min_gap_to"] == "east" and r["min_box_gap_m"] == 0.0


def test_judge_fails_without_any_data():
    r = ac.judge([], [], 0.0, fc.footprint(), arena_map.boxes("v7"), GATE, [], [], None)
    assert r["verdict"] == "FAIL" and not any(r["checks"].values())


# ---- 고장을 넣은 판(P1): 옮겨 놓은 자리에서의 막힘 ----
SPOT = (0.606, 0.704, -0.105)
FAULT = {"case": "P1", "spot": list(SPOT), "told": [0.651, 0.714, -0.105], "placed_at": 13.0, "released_at": 15.0}


def moved_run(leave=20.0, end=40.0):
    """13.0 s에 SPOT으로 옮겨지고, leave에 12 cm 물러난 뒤 아래로 돌아 동쪽으로 간다."""
    rows, t = [], 5.0
    while t < end:
        s = t - leave
        if t <= 13.0:
            x, y, yaw = 0.64 + 0.05 * max(0.0, t - 11.0), 0.103 + 0.091 * min(1.0, max(0.0, t - 10.0)), 0.0
        elif s < 0:
            x, y, yaw = SPOT
        elif s < 1.5:
            x, y, yaw = SPOT[0] - 0.08 * s, SPOT[1], SPOT[2]
        elif s < 4.0:
            x, y, yaw = 0.486, 0.704 - 0.055 * (s - 1.5) * 1.5, -math.pi / 2
        else:
            x, y, yaw = min(1.5, 0.486 + 0.1 * (s - 4.0)), 0.498, 0.0
        rows.append((round(t, 3), x, y, yaw))
        t += 0.03
    return rows


def told(t, x, y, yaw=-0.105):
    return {"t": t, "in": "on_robot_state", "args": ["pode1", x, y, yaw, "MOVING", -1.0, "pode1"]}


def test_stuck_after_being_placed_counts_from_the_placing_and_only_near_the_spot():
    t, at = ac.stuck(moved_run(), 10.0, {}, FAULT)
    assert t == pytest.approx(13.0, abs=0.04) and at == pytest.approx(SPOT[:2])
    assert ac.stuck(moved_run(leave=13.2), 10.0, {}, FAULT) is None  # 1 s를 서지 않음
    assert ac.stuck(moved_run(), 10.0, {}, {**FAULT, "placed_at": None}) is None  # 옮기지 못한 판
    far = [(13.03 + 0.03 * i, 0.606, 0.35, 0.0) for i in range(100)]
    assert ac.stuck(far, 10.0, {}, FAULT) is None


def test_a_placed_run_records_the_belief_and_the_gap():
    lines = [sent(10.0), told(12.9, 0.7, 0.19), told(13.3, 0.650, 0.713), told(15.1, 0.640, 0.710), *[{**e, "t": e["t"] + 6} for e in AGENT]]
    r = judge(lines, truth=moved_run(), scene={}, fault=FAULT)
    assert r["verdict"] == "PASS" and r["solved_by"] == "agent" and r["stuck_s"] == pytest.approx(13.0, abs=0.04)
    assert r["fault"] == FAULT
    after = {b["after_s"]: b for b in r["believed_off"]}
    assert (after[0.5]["dx"], after[0.5]["dy"]) == pytest.approx((0.044, 0.009), abs=1e-6)
    assert (after[2.0]["dx"], after[2.0]["dy"]) == pytest.approx((0.034, 0.006), abs=1e-6)
    assert r["min_gap_after_m"] == pytest.approx(0.0127, abs=0.001) and r["contacts"] == [] and r["held_before"] == []


def test_contacts_are_split_by_when_the_agent_took_over():
    lines = [sent(10.0), *[{**e, "t": e["t"] + 6} for e in AGENT]]  # 18.0에 맡음
    r = judge(lines, truth=moved_run(), scene={}, fault=FAULT, blocked=[16.0, 25.0])  # 계산 로봇이 닿는 움직임을 막은 때
    assert [c["t"] for c in r["contacts"]] == [16.0, 25.0] and [c["t"] for c in r["held_before"]] == [16.0]
    assert not r["checks"]["no contact"] and r["verdict"] == "FAIL"


# ---- 판이 끝나는 때 ----
def test_the_run_ends_at_the_work_front_isolation_or_the_limit():
    start = [sent(10.0), *AGENT]
    last = sent(20.0, 7, "W_F", (1.82, 0.475))
    done = {"t": 25.0, "in": "on_move_result", "args": ["pode1", 7, True, "", 1]}
    other = {"t": 25.0, "in": "on_move_result", "args": ["pode1", 1, True, "", 1]}
    assert ac.finish_time([*start, last, done]) == 25.0 and ac.finish_time([*start, last, other]) is None
    assert ac.finish_time([*start, out(20.0, "ROBOT_ISOLATED")]) == 20.0
    assert ac.finish_time([*start, out(149.0, "X")]) is None and ac.finish_time([*start, out(151.0, "X")]) == 151.0


# ---- 상자 ----
def test_box_argument():
    assert arena_map.box("0.525,0.27,0.09,0.14") == pytest.approx((0.48, 0.20, 0.57, 0.34, 0.25))
    with pytest.raises(ValueError):
        arena_map.box("0.5,0.2,0.1")


def test_lidar_sees_the_box():
    """칸 앞 로봇의 라이다 높이가 상자보다 낮고, 계산 레이가 상자 면까지 거리를 준다."""
    x, y, yaw = bm.lidar_pose((*STUCK, math.pi / 2))
    assert 0.028 + bm.LIDAR_IN_BASE[2] < GATE["east"][4]
    b = GATE["east"]
    a = math.atan2(0.25 - y, b[0] - x)
    hit = bm._box_distance(x, y, math.cos(a), math.sin(a), ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, b[2] - b[0], b[3] - b[1], b[4]))
    assert hit == pytest.approx(math.hypot(b[0] - x, 0.25 - y), abs=1e-6)
