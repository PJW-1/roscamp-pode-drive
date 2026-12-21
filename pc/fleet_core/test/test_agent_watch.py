"""에이전트 복구(agent_recovery)의 관제 쪽: 부르는 때, 맡은 동안 룰 복구 멈춤, 넘기기, 기억, 도구 검사.

LLM은 부르지 않는다. 판단은 시험이 넣는 가짜 advisor(Scripted)가 정한다. 실제 Strands · MCP 경로는
test_agent_advisor.py가 본다(그 패키지가 있을 때만).
"""
import math
from dataclasses import replace

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.geometry import Scene, clearance
from fleet_core.agent_recovery.memory import SOLVED, Memory, Record, situation_of
from fleet_core.agent_recovery.runner import Runner
from fleet_core.agent_recovery.view import Frame, FrozenGateway, Other
from fleet_core.common.commands import RelocalizeCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from test_zone_block_marks import Seeing, from_work_to_outbound

EXPRESS_BOX = (1.0, 0.89, 0.15)  # 급행(X_W -> X_E) 가운데 상자


class Facing(Seeing):
    """움직이는 쪽을 보고 보고한다(하네스 로봇은 명령 끝에서만 방향을 바꾼다). 물러날 때는 앞을 그대로 둔다."""

    def _advance(self, bot, speed):
        before = (bot.x, bot.y)
        super()._advance(bot, speed)
        dx, dy = bot.x - before[0], bot.y - before[1]
        if math.hypot(dx, dy) > 1e-6 and not isinstance(bot.cmd, RetreatCmd) and not (
                bot.run is not None and getattr(bot.run.next_segment(), "mode", "") == "retreat"):
            bot.yaw = math.atan2(dy, dx)


def start(params=None):
    return from_work_to_outbound(world_type=Facing, params=params)


def on(**kw):
    base = dict(agent_recovery=True, agent_sync=True, agent_run_id="t1")
    base.update(kw)
    return replace(load_params(), **base)


class Scripted:
    """판단마다 정해 둔 도구를 차례로 부른다. 도구 이름 None이면 아무것도 고르지 않는다."""

    def __init__(self, dispatch, plan):
        self.dispatch, self.plan, self.asked = dispatch, list(plan), []

    def decide(self, snapshot):
        self.asked.append(snapshot)
        step = self.plan.pop(0) if self.plan else (None, {})
        tool, args = step
        robot = snapshot["robot"]
        result = None
        if tool == C.BACK_UP:
            result = self.dispatch.back_up(robot, args["distance_m"])
        elif tool == C.WAIT:
            result = self.dispatch.wait(robot, args["seconds"])
        elif tool == C.MOVE_TO:
            result = self.dispatch.move_to(robot, args["x"], args["y"])
        elif tool == C.RELOCALIZE:
            result = self.dispatch.relocalize(robot)
        elif tool == "never":
            return C.Decision(C.FROM_FAKE, handoff=C.TIMEOUT, calls=1, latency_s=5.0)
        action = C.Action(tool, args) if result is not None and result.ok else None
        return C.Decision(C.FROM_FAKE, action, result, calls=1, latency_s=0.5)


def give(world, plan):
    """world의 관제에 가짜 advisor를 넣고 돌려준다."""
    made = {}

    def factory(dispatch):
        made["a"] = Scripted(dispatch, plan)
        return made["a"]
    book = world.traffic._agent_book()
    book.runner = Runner(factory, sync=True)
    book.runner._get()
    return made["a"]


def codes(world, robot="pode1"):
    return world.codes(robot)


# ---- 끔 ----

def test_the_switch_is_off_in_the_shipped_params():
    p = load_params()
    assert p.agent_recovery is False
    assert p.agent_still_s == 3.0 and p.agent_timeout_s == 5.0 and p.agent_call_cap == 20


def test_off_nothing_changes_for_a_blocked_robot():
    world, _ = from_work_to_outbound()
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "ZONE_MARKED_BLOCKED" in codes(world), 120.0)
    assert not [c for c in world.codes() if c.startswith("AGENT_")]
    assert "_agent_bk" not in world.traffic.__dict__


# ---- 부르는 때 ----

def test_on_a_robot_still_for_three_seconds_is_taken_before_any_rule_recovery():
    world, _ = start(on())
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    snap = advisor.asked[0]
    assert snap["trigger"] == C.STILL and snap["still_s"] >= 3.0
    assert snap["blockers"] and snap["blockers"][0]["kind"] == "unknown"
    assert set(snap["clearance_m"]) == {"front", "back", "left", "right"}
    first = codes(world).index("AGENT_TRIGGER")
    assert "ZONE_MARKED_BLOCKED" not in codes(world)[:first]
    assert "GOAL_STALLED" not in codes(world)[:first]


def test_a_person_in_front_is_a_normal_wait():
    class PersonSeeing(Seeing):
        def report(self):
            for bot in self.bots.values():
                state = self._state(bot)
                seen = self.seen(bot) if state == "BLOCKED" else None
                self.traffic.on_robot_state(bot.name, bot.x, bot.y, bot.yaw, state,
                                            obstacle=seen and (*seen, "person"))
    world, _ = from_work_to_outbound(world_type=PersonSeeing, params=on())
    give(world, [])
    world.obstacles.append(EXPRESS_BOX)
    world.run(30.0)
    assert "AGENT_TRIGGER" not in codes(world)


def test_a_robot_waiting_for_a_zone_is_not_taken():
    world = Seeing(starts={"pode1": "W", "pode2": "P-2", "pode3": "P-3"}, params=on())
    give(world, [])
    world.report()
    traffic = world.traffic
    m = traffic._robots["pode1"]
    traffic._agent_book()
    # 구역 대기로 적힌 로봇은 정상으로 서 있다
    traffic.grants.note_waiting("pode1", ("EXPRESS",))
    assert traffic._agent_normal(m, world.now)


# ---- 맡은 동안 ----

def test_while_held_no_rule_recovery_touches_it_and_the_agent_backs_it_up():
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})] * 3)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 120.0)
    backs = [c for c in world.sent(RetreatCmd, "pode1")]
    assert backs and math.isclose(backs[-1].distance_m, 0.06)
    assert backs[-1].speed_mps <= 0.12
    m = world.traffic._robots["pode1"]
    assert world.traffic._agent_holds(m)
    assert not world.traffic._to_parking(m, "INFO", "X", "x")


def test_the_same_box_again_ends_in_a_handoff_after_the_tries_and_rules_take_over():
    world, call = start(on(agent_max_tries=2))
    advisor = give(world, [(C.BACK_UP, {"distance_m": 0.06}), (C.BACK_UP, {"distance_m": 0.08})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 200.0)
    detail = next(e.detail for e in world.events if e.code == "AGENT_HANDOFF")
    assert detail.startswith(C.TRIES)
    assert "AGENT_RETRY" in codes(world)
    # 두 번째 물음에는 앞서 해 본 방법이 실패로 들어 있다
    tried = advisor.asked[1]["tried"]
    assert tried[0]["tool"] == C.BACK_UP and tried[0]["solved"] is False
    after = codes(world).index("AGENT_HANDOFF")
    assert world.run_until(lambda: "ZONE_MARKED_BLOCKED" in codes(world)[after:], 120.0)


def test_no_answer_in_time_hands_off_at_once():
    world, _ = start(on())
    give(world, [("never", {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    detail = next(e.detail for e in world.events if e.code == "AGENT_HANDOFF")
    assert detail.startswith(C.TIMEOUT)
    assert not world.traffic._agent_holds(world.traffic._robots["pode1"])


def test_a_plan_failure_is_taken_and_handed_back_as_the_same_rule_attempt():
    world = Seeing(starts={"pode1": "W", "pode2": "P-2", "pode3": "P-3"}, params=on())
    give(world, [(None, {})])
    world.report()
    traffic = world.traffic
    m = traffic._robots["pode1"]
    call = world.call("OUTBOUND", "pode1")
    assert call
    assert world.run_until(lambda: m.goal is not None, 10.0)
    goal_id = m.goal.id
    traffic.on_move_result("pode1", goal_id, False, "NAV_ABORTED")
    assert "AGENT_TRIGGER" in codes(world) or world.run_until(
        lambda: "AGENT_TRIGGER" in codes(world), 2.0)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 10.0)
    # 넘기면 룰 복구가 그 실패를 센다(attempt 1)
    assert "GOAL_RETRY" in codes(world) and m.attempts == 1


def test_relocalize_sends_the_command():
    world, _ = start(on())
    give(world, [(C.RELOCALIZE, {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 120.0)
    assert world.sent(RelocalizeCmd, "pode1")


# ---- 기억 ----

def test_a_method_solved_in_two_runs_is_used_without_asking(tmp_path):
    path = tmp_path / "memory.jsonl"
    world, _ = start(on(agent_memory_path=str(path)))
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    situation = world.traffic._agent_book().eps["pode1"].situation
    asked = len(advisor.asked)
    # 같은 상황에서 두 판 성공한 후진을 기억에 넣고 다시 맡게 한다
    memory = world.traffic._agent_book().memory
    for run in ("r1", "r2"):
        memory.add(Record(run, "pode1", situation, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
    ep = world.traffic._agent_book().eps["pode1"]
    world.traffic._agent_failed_try(world.traffic._robots["pode1"], ep, world.now, "test")
    world.step()  # 관제가 낸 사건을 하네스가 받는다
    assert len(advisor.asked) == asked
    decision = [e.detail for e in world.events if e.code == "AGENT_DECISION"][-1]
    assert decision.startswith("memory back_up")


def test_memory_trusts_after_two_runs_and_drops_trust_after_a_direct_failure():
    mem = Memory()
    key = "transport|still|object|EXPRESS|-|-"
    mem.add(Record("r1", "p", key, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
    mem.add(Record("r1", "p", key, "back_up:0.06", SOLVED, C.FROM_LLM, 2.0))
    assert mem.trusted(key) is None, "one run is not enough"
    mem.add(Record("r2", "p", key, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
    assert mem.trusted(key) == "back_up:0.06"
    mem.add(Record("r3", "p", key, "back_up:0.06", "failed", C.FROM_MEMORY, 1.0))
    assert mem.trusted(key) is None, "a failed direct use asks the LLM again"
    mem.add(Record("r4", "p", key, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
    mem.add(Record("r5", "p", key, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
    assert mem.trusted(key) == "back_up:0.06"


def test_memory_survives_a_restart(tmp_path):
    path = tmp_path / "m.jsonl"
    mem = Memory(path)
    for run in ("a", "b"):
        mem.add(Record(run, "p", "k", "wait:5", SOLVED, C.FROM_LLM, 1.0))
    assert Memory(path).trusted("k") == "wait:5"


def test_situation_key_ignores_exact_positions():
    a = {"role": "transport", "trigger": "still", "blockers": [{"kind": "object", "x": 1.0}]}
    b = {"role": "transport", "trigger": "still", "blockers": [{"kind": "object", "x": 1.04}]}
    assert situation_of(a, "EXPRESS").key() == situation_of(b, "EXPRESS").key()


# ---- 도구 검사 ----

def frame(pose=(1.0, 0.89, 0.0), held=("EXPRESS",), others=(), layout="d2"):
    site = load_fleet_map(layout)
    discs = [(o.x, o.y, o.body_m) for o in others]
    return Frame("pode1", "transport", pose, site.zone_at(*pose[:2]) or "", held, site,
                 Scene(site, 0.085, discs), tuple(others), C.STILL)


def test_tools_reject_values_out_of_range_and_other_robots():
    gate = FrozenGateway(frame())
    assert gate.back_up("pode1", 0.5).status == C.REJECTED
    assert gate.wait("pode1", 60).status == C.REJECTED
    assert gate.back_up("pode2", 0.06).status == C.REJECTED
    assert gate.move_to("pode1", 3.0, 0.89).status == C.REJECTED
    assert gate.rl_escape("pode1").status == C.UNAVAILABLE
    assert gate.make_way("pode1", "pode9").status == C.REJECTED
    assert gate.chosen is None


def test_only_one_action_is_accepted_and_a_closed_decision_rejects():
    gate = FrozenGateway(frame())
    assert gate.wait("pode1", 3).ok
    assert gate.wait("pode1", 4).status == C.REJECTED
    gate2 = FrozenGateway(frame())
    gate2.close()
    assert gate2.wait("pode1", 3).status == C.REJECTED


def test_backing_out_of_the_zones_it_holds_is_rejected():
    site = load_fleet_map("d2")
    x, y = site.node_pose("X_W")
    gate = FrozenGateway(frame(pose=(x + 0.02, y, 0.0), held=("EXPRESS",)))
    assert gate.back_up("pode1", 0.15).status == C.REJECTED


def test_make_way_rejects_a_moving_or_broken_robot():
    busy = Other("pode2", 1.3, 0.89, "MOVING", "TO_WORK", "move", "", False)
    broken = Other("pode3", 0.7, 0.89, "IDLE", "IDLE", "", "ERROR", False)
    gate = FrozenGateway(frame(others=(busy, broken)))
    assert gate.make_way("pode1", "pode2").status == C.REJECTED
    assert gate.make_way("pode1", "pode3").status == C.REJECTED


def test_clearance_sees_a_robot_behind():
    behind = Other("pode2", 0.8, 0.89, "IDLE", "IDLE", "", "", False)
    f = frame(others=(behind,))
    room = clearance(f.scene, f.pose)
    assert room["back"] == pytest.approx(0.2 - 0.17, abs=0.02)
    assert room["front"] > room["back"]
