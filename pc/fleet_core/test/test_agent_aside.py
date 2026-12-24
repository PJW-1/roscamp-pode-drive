"""make_way의 left · right: 다른 로봇이 그 자리에서 통로 한쪽 면에 붙어 서서 길을 내주는가(사용자 지시 12-24 저녁).
어느 로봇이 어느 쪽인지는 모델이 고르고, 설 자리와 길은 관제가 청소 로봇의 붙어 서기 계산(tuck)으로 정해 검사한다."""
import json
import math
from dataclasses import replace

import agent_scenes as S
import numpy as np
import pytest
from agent_local import local_costmap, outline
from fleet_core import tuck
from fleet_core.agent_recovery import aside, drive
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.geometry import Scene
from fleet_core.agent_recovery.local_map import LocalMap, NearView
from fleet_core.agent_recovery.memory import action_of, method_of
from fleet_core.agent_recovery.view import Frame, FrozenGateway, Other, inside_held, snapshot
from fleet_core.common.commands import CancelCmd, MoveCmd, RetreatCmd
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.mission import SELF_RECOVERING
from fleet_core.traffic.zone.agent_watch import PASS_HOLD_S, STOP_GAP_M, Episode
from test_agent_watch import codes, give, on

V7 = load_fleet_map("v7")
A, B = (1.130, 0.695, 0.0), (0.600, 0.600, 0.0)  # 막힌 로봇과 그 뒤의 로봇
BOXES = ((0.965, 0.444, 1.065, 0.574), (1.230, 0.584, 1.330, 0.714))
R = 0.085


def one(name, pose, others, boxes=BOXES, **kw):
    """name의 로봇이 보는 둘레로 만든 Frame. others는 (이름, 자세)들."""
    bodies = [(x - 0.055, y - 0.055, x + 0.055, y + 0.055) for _, (x, y, _) in others]
    pts = np.vstack([outline(V7.bounds(), -0.002), *(outline(s) for s in V7.shelves), *(outline(b, 0.0) for b in (*boxes, *bodies))])
    near = NearView(LocalMap(local_costmap(pose, pts), (0.0, 0.0, 0.0)), pose, V7)
    seen = tuple(Other(n, *p[:2], "IDLE", "IDLE", "", "", False, yaw=p[2]) for n, p in others)
    return replace(Frame(name, "transport", pose, "HALL", ("HALL",), V7, Scene(V7, R, [(o.x, o.y, R) for o in seen]), seen, C.PLAN_FAIL,
                         near=near), **kw)


def scene(a=A, b=B, boxes=BOXES, **other):
    f = one("pode1", a, [("pode2", b)], boxes, asides={"pode2": one("pode2", b, [("pode1", a)], boxes)})
    return replace(f, others=tuple(replace(o, **other) for o in f.others))


def ask(f, to, robot="pode2"):
    return FrozenGateway(f).make_way("pode1", robot, to)


# ---- 붙어 서기 계산: 쪽을 고를 수 있고, 안 고르면 청소 로봇이 쓰던 그대로다 ----
def test_the_tuck_plan_takes_a_side_and_keeps_its_old_one():
    kw = dict(clear=0.05, radius=0.08, rows=0)
    old = tuck.plan(V7.shelves, V7.bounds(), B[:2], 0.0, 0, **kw)
    assert old == tuck.plan(V7.shelves, V7.bounds(), B[:2], 0.0, 0, low=False, **kw)
    low = tuck.plan(V7.shelves, V7.bounds(), B[:2], 0.0, 0, low=True, **kw)
    assert old.spot[1] == pytest.approx(0.754 - 0.05 - tuck.BODY_HALF_M) and low.spot[1] == pytest.approx(0.404 + 0.05 + tuck.BODY_HALF_M)


# ---- 설 자리와 길 ----
@pytest.mark.parametrize("yaw, to", [(0.0, C.RIGHT), (math.pi, C.LEFT)])
def test_left_and_right_are_as_the_other_robot_faces(yaw, to):
    f = one("pode2", (0.85, 0.60, yaw), [], boxes=())
    why, got = aside.plan(f, to)
    assert why == "" and got.spot[1] == pytest.approx(0.51) and (got.spot[0] > 0.85) is (yaw == 0.0)
    assert math.isclose(abs(got.spot[2]), yaw, abs_tol=1e-9)


def test_the_way_is_checked_and_ends_along_the_aisle_beyond_the_spot():
    f = scene().asides["pode2"]
    why, got = aside.plan(f, C.RIGHT)
    assert why == "" and drive.check(f, got.legs, inside_held) == ""
    assert got.path[0][:2] == pytest.approx(B[:2]) and got.path[-1] == pytest.approx((got.spot[0] + drive.SHORT_M, got.spot[1], 0.0))
    assert max(math.dist(p[:2], q[:2]) for p, q in zip(got.path, got.path[1:], strict=False)) < 0.03
    assert got.beside_m == pytest.approx(0.35 - 0.05 - 2 * tuck.BODY_HALF_M)


def test_it_goes_less_far_when_something_stands_ahead():
    near_box = scene(boxes=((0.915, 0.444, 1.015, 0.574), BOXES[1])).asides["pode2"]
    (_, far), (why, got) = aside.plan(scene().asides["pode2"], C.RIGHT), aside.plan(near_box, C.RIGHT)
    assert why == "" and got.spot[0] == pytest.approx(0.785) and far.spot[0] > got.spot[0]


def test_the_spot_leaves_room_for_a_pose_that_shifts_on_the_way():
    """가는 동안 위치 추정이 몇 cm 바뀌어 앞의 상자가 가까워 보여도 감시가 세우지 않는다(12-24 두 대 장면 점검 H3: 다 와서 섰다)."""
    _, got = aside.plan(scene().asides["pode2"], C.RIGHT)
    closer = one("pode2", B, [("pode1", A)], tuple((x0 - 0.03, y0, x1 - 0.03, y1) for x0, y0, x1, y1 in BOXES)).near
    assert closer.sweep([drive.body_frame(B, q) for q in got.road], STOP_GAP_M) == ""


def test_the_stuck_robot_can_back_past_the_robot_that_went_aside():
    """붙어 선 뒤에는 관제의 같은 검사로 곧은 후진 네 번이 되고, 그 전에는 안 된다."""
    out = "back 0.15; back 0.15; back 0.15; back 0.15"
    a = (A[0], A[1] + 0.014, 0.0)  # 관제가 믿는 자리(cases6.yaml Z)
    assert not FrozenGateway(scene(a)).drive("pode1", out).ok
    _, got = aside.plan(scene(a).asides["pode2"], C.RIGHT)
    assert FrozenGateway(scene(a, got.spot)).drive("pode1", out).ok


# ---- 도구: 받아들임 · 거절 ----
def test_the_gateway_takes_it_and_says_where_the_other_robot_goes():
    f = scene()
    gate = FrozenGateway(f)
    got = gate.make_way("pode1", "pode2", C.RIGHT)
    assert got.ok and "(0.80, 0.51)" in got.detail and "0.19 m" in got.detail
    assert gate.chosen == C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": C.RIGHT})
    assert ask(f, C.PARKING).ok


@pytest.mark.parametrize("f, to, why", [
    (scene(b=(0.60, 0.514, 0.0)), C.RIGHT, "already"),
    (scene(b=(0.30, 0.45, 0.0)), C.RIGHT, "aisle"),  # 넓은 마당
    (scene(b=(0.85, 0.60, math.radians(40))), C.RIGHT, "along"),
    (scene(boxes=(*BOXES, (0.74, 0.42, 0.80, 0.50))), C.RIGHT, "touch"),
    (scene(goal="move"), C.RIGHT, "on its way"), (scene(fault="ERROR"), C.RIGHT, "cannot move"),
    (scene(), "up", "parking, left or right"),
])
def test_what_does_not_fit_comes_back_with_the_reason(f, to, why):
    got = ask(f, to)
    assert got.status == C.REJECTED and why in got.detail, got.detail


def test_without_the_other_robots_own_map_or_after_two_times_it_is_refused():
    f = scene()
    blind = replace(f, asides={"pode2": replace(f.asides["pode2"], near=None)})
    assert "unknown" in ask(blind, C.RIGHT).detail and ask(blind, C.PARKING).ok
    for to in (C.RIGHT, C.PARKING):  # 지금 움직이면 안 되는 로봇은 asides에 없다
        assert "no moves now" in ask(replace(f, asides={}), to).detail
    assert "does not fit the map" in ask(replace(f, asides={"pode2": replace(f.asides["pode2"], lost=True)}), C.RIGHT).detail
    assert "enough" in ask(replace(f, asides_left=0), C.RIGHT).detail and ask(replace(f, asides_left=0), C.PARKING).ok


# ---- 모델이 보는 것: 다른 로봇이 보는 쪽만 더하고, 붙을 수 있는 자리는 미리 적지 않는다 ----
def test_the_snapshot_tells_which_way_others_face_and_nothing_about_a_spot():
    snap = snapshot(scene(b=(0.60, 0.60, math.radians(12))))
    assert snap["others"][0]["yaw_deg"] == 12.0 and "asides" not in snap
    assert set(snap["others"][0]) == {"robot", "x", "y", "yaw_deg", "state", "phase", "fault", "path_ahead"}


def test_the_side_is_part_of_the_remembered_method():
    parked, right = (C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": to}) for to in (C.PARKING, C.RIGHT))
    assert method_of(parked, A) == "make_way" and method_of(right, A) == "make_way:right"
    snap = {"blockers": [{"robot": "pode2"}]}
    assert action_of("make_way", A, snap) == parked and action_of("make_way:right", A, snap) == right


# ---- 관제 안에서: 뒤 로봇이 비켜 서고, 막힌 로봇이 곧게 물러나 나온다 ----
OUT = "back 0.15; back 0.15; back 0.15; back 0.15"


def go_aside(to=C.RIGHT):
    return C.MAKE_WAY, {"other_robot": "pode2", "to": to}


def two_robots(plan, a=(1.130, 0.709, 0.0), waits=True, **kw):
    world = S.SceneWorld(starts={"pode1": "P-3", "pode2": "P-2"}, params=on(**kw), layout="v7", poses={"pode1": a, "pode2": B},
                         # 이 세계의 로봇은 둥근 몸 + 5 cm 앞에서 선다: 앞 상자를 그만큼 물려 놓는다
                         things=[S.Thing(1.075, 0.509, 0.05), S.Thing(1.280, 0.649, 0.055)])
    advisor = give(world, plan)
    world.traffic.set_basket_check("pode2", waits)  # 사람의 확인을 기다리며 서 있는 로봇: 관제가 스스로 보내지 않는다
    world.report()
    world.call("WORK", "pode1")
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 30.0)
    return world, advisor, world.traffic._agent_book()


def moves(world, robot):
    return [c for c in world.sent(MoveCmd, robot) if c.target_id == "AGENT"]


@pytest.mark.parametrize("what", ["fault", "comm", "recovering", "silent"])
@pytest.mark.parametrize("to", [C.PARKING, C.RIGHT])
def test_a_robot_that_broke_down_after_the_question_is_not_sent_away(to, what):
    """물을 때는 멀쩡하던 로봇이 답이 오기 전에 고장 나거나, 끊기거나(관제가 아직 끊김으로 적기 전도), 스스로 빠져나오는 중이다:
    주차 칸으로도, 한쪽으로도 보내지 않는다."""
    world, advisor, book = two_robots([(None, {})])
    assert world.run_until(lambda: advisor.asked, 10.0)
    t, m, other = world.traffic, world.traffic._robots["pode1"], world.traffic._robots["pode2"]
    ep = Episode("pode1", C.PLAN_FAIL, "", world.now, (m.x, m.y, m.yaw), 0)
    book.eps["pode1"], sent = ep, len(world.sent(MoveCmd, "pode2"))
    if what == "recovering":
        other.report.robot_state = SELF_RECOVERING
    elif what == "silent":
        other.report.last_seen = world.now - t.params.comm_timeout_s - 0.1
    else:
        setattr(other.health, what, "MOTOR_FAULT" if what == "fault" else "COMM_LOST")
    t._agent_apply(m, ep, C.Action(C.MAKE_WAY, {"other_robot": "pode2", "to": to}), C.FROM_LLM, world.now)
    assert len(world.sent(MoveCmd, "pode2")) == sent and other.goal is None and other.route is None
    assert "nothing moved" in ep.tried[-1]["result"] and ep.action is None


def test_the_other_robot_moves_over_and_the_stuck_one_is_asked_again_without_a_lost_try():
    world, advisor, book = two_robots([go_aside(), (C.DRIVE, {"steps": OUT})], agent_max_tries=1)
    assert world.run_until(lambda: moves(world, "pode2"), 10.0)
    ep = book.eps["pode1"]
    m = world.traffic._robots["pode2"]
    assert world.traffic._agent_holds(m) and world.traffic._agent_quiet(m) and m.goal.kind == "agent"
    assert not world.sent(RetreatCmd, "pode1")  # 막힌 로봇은 그동안 서 있다
    assert world.run_until(lambda: len(advisor.asked) == 2, 20.0)
    bot = world.bots["pode2"]
    assert bot.y == pytest.approx(0.51, abs=0.01) and ep.tries == 0
    told, = advisor.asked[1]["tried"]
    assert told["args"] == {"other_robot": "pode2", "to": C.RIGHT} and told["solved"] is False
    assert "now stands at" in told["result"] and "has not moved" in told["result"]
    assert advisor.asked[1]["others"][0]["y"] == pytest.approx(0.51, abs=0.01)
    assert world.run_until(lambda: "AGENT_SOLVED" in codes(world), 60.0), codes(world)
    assert world.bots["pode1"].x < 0.60 and world.traffic._agent_holds(m)  # 아직 곁에 있다
    assert world.run_until(lambda: not world.traffic._agent_holds(m), 40.0)  # 지나가면 놓아준다


def test_a_failed_move_of_the_other_robot_is_a_failed_try_and_it_is_let_go():
    world, advisor, book = two_robots([go_aside(), (None, {})])
    assert world.run_until(lambda: moves(world, "pode2"), 10.0)
    ep, m = book.eps["pode1"], world.traffic._robots["pode2"]
    world.traffic.on_move_result("pode2", ep.goal_id, False, "NAV_ABORTED")
    assert ep.tries == 1 and m.goal is None and not world.traffic._agent_holds(m)
    assert "NAV_ABORTED" in ep.tried[0]["result"]


@pytest.mark.parametrize("what", ["box", "stop", "fault", "drop"])
def test_the_other_robot_is_stopped_when_it_must_not_go_on(what):
    world, advisor, book = two_robots([go_aside(), (None, {})])
    assert world.run_until(lambda: moves(world, "pode2"), 10.0)
    ep, t = book.eps["pode1"], world.traffic
    m, goal = t._robots["pode2"], ep.goal_id
    if what == "box":
        world.add(S.Thing(0.80, 0.50, 0.04))  # 가는 길에 물체가 생겼다
    elif what == "stop":
        m.manual_hold = True
    elif what == "fault":
        m.health.fault = "MOTOR_FAULT"
    else:
        t._agent_drop(t._robots["pode1"], ep, world.now, "test")
        world.step()
    assert world.run_until(lambda: m.goal is None, 3.0)
    assert any(c.goal_id == goal for c in world.sent(CancelCmd, "pode2"))
    assert not t._agent_stands_aside(m)


def test_a_later_failed_try_leaves_the_other_robot_where_it_stands():
    world, advisor, book = two_robots([go_aside(), (C.BACK_UP, {"distance_m": 0.05}), (C.WAIT, {"seconds": 5.0})])
    assert world.run_until(lambda: len(advisor.asked) == 3, 40.0)
    assert world.traffic._agent_holds(world.traffic._robots["pode2"]) and book.eps["pode1"].tries == 1


def test_every_robot_that_moved_over_stays_held_until_the_jam_ends():
    """둘째 로봇에게 시켜도 먼저 붙어 선 로봇은 붙잡아 둔다. 주차 칸으로 보내면 그 로봇만 놓는다."""
    world, advisor, book = two_robots([go_aside(), (None, {})])
    t = world.traffic
    first, ep = t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: len(advisor.asked) == 2, 20.0) and ep.held == ("pode2",)
    ep.aside, ep.other, ep.held = True, "pode3", ("pode2", "pode3")  # 둘째 로봇이 가는 중
    assert t._agent_stands_aside(first)
    t._agent_stop_aside(ep)  # 둘째가 실패했다
    assert t._agent_stands_aside(first) and ep.held == ("pode2",)
    t._agent_drop(t._robots["pode1"], ep, world.now, "test")
    assert not t._agent_stands_aside(first)


def beside(end="_agent_solved"):
    """붙어 선 pode2의 바로 옆에서 pode1의 막힘이 끝난 때."""
    world, advisor, book = two_robots([go_aside(), (None, {})])
    assert world.run_until(lambda: len(advisor.asked) == 2, 20.0)
    t, bot = world.traffic, world.bots["pode2"]
    m, o = t._robots["pode1"], t._robots["pode2"]
    m.x, m.y = bot.x + 0.04, 0.695
    getattr(t, end)(m, book.eps["pode1"], world.now)
    assert "pode1" not in book.eps
    return world, book, m, o


@pytest.mark.parametrize("end", ["_agent_solved", "_agent_released"])
def test_the_robot_that_moved_over_stays_until_the_other_has_passed(end):
    world, book, m, o = beside(end)
    t, x = world.traffic, m.x
    for dx in (0.0, -0.10, -0.20):
        m.x = x + dx
        t._agent_let_pass(world.now)
        assert t._agent_stands_aside(o) and t._agent_quiet(o), dx
    m.x = x - 0.40
    t._agent_let_pass(world.now)
    assert not t._agent_stands_aside(o)


@pytest.mark.parametrize("why", ["time", "gone", "idle"])
def test_it_is_not_held_for_ever(why):
    world, book, m, o = beside()
    t, now = world.traffic, world.now
    if why == "time":
        now += PASS_HOLD_S
    elif why == "gone":
        m.health.fault = "MOTOR_FAULT"
    else:
        m.goal, m.dest, m.route = None, None, None
    t._agent_let_pass(now)
    assert not t._agent_stands_aside(o)


def test_giving_up_also_waits_until_the_other_has_passed():
    """규칙에 넘긴 뒤 원래 길을 다시 보내므로, 곁에 붙어 선 로봇은 여전히 그대로 둔다."""
    world, advisor, book = two_robots([go_aside(), (None, {})])
    assert world.run_until(lambda: len(advisor.asked) == 2, 20.0)
    t = world.traffic
    m, o = t._robots["pode1"], t._robots["pode2"]
    t._agent_handoff(m, book.eps["pode1"], world.now, C.NO_ACTION, "test")
    assert "pode1" not in book.eps and t._agent_stands_aside(o)
    t._agent_isolate(m, "test")  # 격리되면 놓는다
    assert not m.available
    t._agent_let_pass(world.now)
    assert not t._agent_stands_aside(o)


def test_the_next_jam_of_the_same_robot_keeps_it_held():
    world, book, m, o = beside()
    t = world.traffic
    t._agent_start(m, C.PLAN_FAIL, "NAV_ABORTED", world.now, None)
    assert book.eps["pode1"].held == ("pode2",) and not book.passing
    assert t._agent_stands_aside(o) and not t._agent_lent(o, m)


def test_asking_a_held_robot_again_and_failing_keeps_it_held(monkeypatch):
    way = aside.plan(scene().asides["pode2"], C.RIGHT)
    assert way[0] == ""
    monkeypatch.setattr(aside, "plan", lambda *_: way)  # 이미 붙어 선 뒤에도 한 번 더 옮길 자리가 있다고 하자
    world, advisor, book = two_robots([go_aside(), go_aside(), (None, {})])
    t = world.traffic
    o, ep = t._robots["pode2"], book.eps["pode1"]
    assert world.run_until(lambda: ep.asides == 2 and o.goal is not None, 40.0), codes(world)
    t.on_move_result("pode2", ep.goal_id, False, "NAV_ABORTED")
    assert ep.tries == 1 and o.goal is None and t._agent_stands_aside(o)


def test_a_robot_held_for_another_jam_is_left_alone():
    world, advisor, book = two_robots([go_aside(), (None, {})])
    t = world.traffic
    assert world.run_until(lambda: len(advisor.asked) == 2, 20.0)
    ep = book.eps["pode1"]
    mine = t._agent_frame(t._robots["pode1"], ep, world.now, asides=True)
    assert "pode2" in mine.asides and not mine.others[0].held_by_agent  # 자기 막힘에서는 다시 시킬 수 있다
    book.eps["pode9"] = replace(ep, robot="pode9", held=("pode2",))
    ep.held = ()
    seen = t._agent_frame(t._robots["pode1"], ep, world.now, asides=True)
    assert seen.asides == {} and seen.others[0].held_by_agent
    del book.eps["pode9"]


def test_a_parking_that_cannot_be_sent_keeps_the_robot_held():
    world, advisor, book = two_robots([go_aside(), go_aside(C.PARKING), (None, {})])
    t = world.traffic
    t._to_parking = lambda *a, **k: False
    assert world.run_until(lambda: len(advisor.asked) == 3, 40.0), codes(world)
    assert t._agent_stands_aside(t._robots["pode2"])


def test_only_so_many_times_for_one_stuck_robot(monkeypatch):
    monkeypatch.setattr("fleet_core.traffic.zone.agent_watch.ASIDES_MAX", 1)
    world, advisor, book = two_robots([go_aside(), go_aside(C.LEFT)])
    assert world.run_until(lambda: len(advisor.asked) == 2, 60.0), codes(world)
    assert book.eps["pode1"].asides == 1
    assert world.run_until(lambda: C.EV_REFUSED in codes(world), 5.0)
    assert any("enough" in e.detail for e in world.events if e.code == C.EV_REFUSED)


def test_the_decision_record_keeps_the_other_robots_surroundings(tmp_path):
    path = tmp_path / "log.jsonl"
    world, _, _ = two_robots([go_aside()], agent_log_path=str(path))
    assert world.run_until(lambda: moves(world, "pode2") and path.exists(), 10.0)
    first = json.loads(path.read_text(encoding="utf-8").splitlines()[0])
    assert first["asides"]["pode2"]["pose"] == pytest.approx(list(B)) and first["asides"]["pode2"]["near"]["cells"]
