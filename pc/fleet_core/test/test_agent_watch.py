"""에이전트 복구(agent_recovery)의 관제 쪽: 부르는 때, 맡은 동안 룰 복구 멈춤, 넘기기, 기억, 도구 검사.

LLM은 부르지 않는다. 판단은 시험이 넣는 가짜 advisor(Scripted)가 정한다. 실제 Strands · MCP 경로는
test_agent_advisor.py가 본다(그 패키지가 있을 때만).
"""
import json
import math
import time
from dataclasses import replace

import numpy as np
import pytest
from agent_local import disc, fixed_points, local_costmap
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.geometry import Scene, clearance
from fleet_core.agent_recovery.local_map import LocalMap, NearView
from fleet_core.agent_recovery.memory import SOLVED, Memory, Record, situation_of
from fleet_core.agent_recovery.remote import RobotAgent
from fleet_core.agent_recovery.runner import Runner
from fleet_core.agent_recovery.view import (
    Frame,
    FrozenGateway,
    Other,
    back_point,
    people_near,
    snapshot,
)
from fleet_core.common.commands import CancelCmd, RelocalizeCmd, RetreatCmd
from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.zone.agent_watch import STEADY_S
from fleet_core.traffic.zone.clean_avoid import LethalMap
from test_zone_block_marks import Seeing, from_work_to_outbound

EXPRESS_BOX = (1.0, 0.89, 0.15)  # 급행(X_W -> X_E) 가운데 상자
ROBOT_R = 0.085  # 하네스 장애물 원 = 물체 반지름 + 로봇 반지름


class Facing(Seeing):
    """움직이는 쪽을 보고 보고한다(하네스 로봇은 명령 끝에서만 방향을 바꾼다). 물러날 때는 앞을 그대로 둔다.
    보고 때마다 그 로봇의 local costmap(진열대 · 벽 · 장애물)도 넣는다(agent_recovery를 끄면 관제가 받지 않는다)."""

    def report(self):
        super().report()
        self.feed_local()

    def local_bodies(self, bot):
        """로봇이 lidar로 보는 물체 (x, y, 반지름)."""
        return [(x, y, max(r - ROBOT_R, 0.01)) for x, y, r in self.obstacles]

    def feed_local(self):
        if "_fixed" not in self.__dict__:
            self._fixed = fixed_points(self.site)
        for bot in self.bots.values():
            if bot.name in self.silent:
                continue
            points = np.vstack([self._fixed, *(disc(*body) for body in self.local_bodies(bot))])
            self.traffic.agent_local_map(bot.name, local_costmap((bot.x, bot.y), points, self.now),
                                         self.map_odom(bot))

    def map_odom(self, bot) -> tuple:
        """map에서 본 odom 자세. 하네스의 odom은 참 자리 틀이라 보통 0이다."""
        return (0.0, 0.0, 0.0)

    def _advance(self, bot, speed):
        before = (bot.x, bot.y)
        super()._advance(bot, speed)
        dx, dy = bot.x - before[0], bot.y - before[1]
        if math.hypot(dx, dy) > 1e-6 and not isinstance(bot.cmd, RetreatCmd) and not (
                bot.run is not None and getattr(bot.run.next_segment(), "mode", "") == "retreat"):
            bot.yaw = math.atan2(dy, dx)


class Quiet(Facing):
    """막혀도 BLOCKED를 보고하지 않고 MOVING이라고만 한다(소리 없는 멈춤: 3 s 제자리로만 알 수 있다)."""

    def _state(self, bot):
        state = super()._state(bot)
        return "MOVING" if state == "BLOCKED" else state


class Kind(Facing):
    """막혀 서면 kind로 보고하고, recovering 동안은 RECOVERING(로봇 자가 복구)이라고 한다."""
    kind = "person"
    recovering = False

    def report(self):
        for bot in self.bots.values():
            state = self._state(bot)
            seen = self.seen(bot) if state == "BLOCKED" else None
            if state == "BLOCKED" and self.recovering:
                state = "RECOVERING"
            self.traffic.on_robot_state(bot.name, bot.x, bot.y, bot.yaw, state,
                                        obstacle=seen and (*seen, self.kind))
        self.feed_local()


def start(params=None, world_type=Facing):
    return from_work_to_outbound(world_type=world_type, params=params)


def on(**kw):
    base = dict(agent_recovery=True, agent_sync=True, agent_run_id="t1", agent_memory_path="")
    base.update(kw)
    return replace(load_params(), **base)


class Scripted:
    """판단마다 정해 둔 도구를 차례로 부른다. 도구 이름 None이면 아무것도 고르지 않는다."""

    def __init__(self, dispatch, plan, latency=0.5):
        self.dispatch, self.plan, self.asked, self.latency = dispatch, list(plan), [], latency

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
        elif tool == C.DRIVE:
            result = self.dispatch.drive(robot, args["steps"])
        elif tool == C.MAKE_WAY:
            result = self.dispatch.make_way(robot, args["other_robot"], args["to"], *(args[n] for n in ("steps", "stuck_steps") if n in args))
        elif tool == C.DETOUR:
            result = self.dispatch.detour(robot)
        elif tool == "never":
            return C.Decision(C.FROM_FAKE, handoff=C.TIMEOUT, calls=1, latency_s=12.0)
        elif tool == "late":  # 시한을 넘겨 온 후진
            result = self.dispatch.back_up(robot, 0.06)
            return C.Decision(C.FROM_FAKE, C.Action(C.BACK_UP, {"distance_m": 0.06}), result, calls=1,
                              latency_s=14.0)
        elif tool == "error_after":  # 도구는 받았지만 판단이 오류로 끝남
            result = self.dispatch.wait(robot, 2.0)
            return C.Decision(C.FROM_FAKE, C.Action(C.WAIT, {"seconds": 2.0}), result, handoff=C.ERROR,
                              calls=1, latency_s=0.5, note="model down")
        action = C.Action(tool, args) if result is not None and result.ok else None
        return C.Decision(C.FROM_FAKE, action, result, calls=1, latency_s=self.latency)


def give(world, plan, latency=0.5):
    """world의 관제에 가짜 advisor를 넣고 돌려준다."""
    made = {}

    def factory(dispatch):
        made["a"] = Scripted(dispatch, plan, latency)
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
    assert p.agent_still_s == 3.0 and p.agent_timeout_s == 12.0 and p.agent_log_path == "" and p.agent_call_cap == 20


def test_every_default_deadline_is_the_shipped_one():
    import inspect

    from fleet_core.agent_recovery import relay
    from fleet_core.agent_recovery.advisor import AdvisorConfig
    from fleet_core.agent_recovery.remote import RemoteDesk
    from fleet_core.common.params import FleetParams
    limit = load_params().agent_timeout_s
    desk = inspect.signature(RemoteDesk.__init__).parameters["timeout_s"].default
    assert (FleetParams.agent_timeout_s, AdvisorConfig().timeout_s, desk) == (limit, limit, limit)
    assert relay.WAIT_S > limit  # 중계가 판단보다 먼저 끊지 않는다


def test_off_nothing_changes_for_a_blocked_robot():
    world, _ = from_work_to_outbound()
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "ZONE_MARKED_BLOCKED" in codes(world), 120.0)
    assert not [c for c in world.codes() if c.startswith("AGENT_")]
    assert "_agent_bk" not in world.traffic.__dict__


# ---- 부르는 때 ----

def test_on_a_robot_still_for_three_seconds_is_taken_before_any_rule_recovery():
    world, _ = start(on(), world_type=Quiet)
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    snap = advisor.asked[0]
    assert snap["trigger"] == C.STILL and snap["still_s"] >= 3.0
    assert set(snap["clearance_m"]) == {"front", "back", "left", "right"}
    first = codes(world).index("AGENT_TRIGGER")
    assert "ZONE_MARKED_BLOCKED" not in codes(world)[:first]
    assert "GOAL_STALLED" not in codes(world)[:first]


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
    """둘레에 진열대 · 벽만 보이는 모습(다른 로봇은 관제가 아는 자리로만 넣는다)."""
    site = load_fleet_map(layout)
    discs = [(o.x, o.y, o.body_m) for o in others]
    near = NearView(LocalMap(local_costmap(pose, fixed_points(site)), (0.0, 0.0, 0.0)), pose)
    return Frame("pode1", "transport", pose, site.zone_at(*pose[:2]) or "", held, site,
                 Scene(site, 0.085, discs), tuple(others), C.STILL, near=near)


def test_tools_reject_values_out_of_range_and_other_robots():
    gate = FrozenGateway(frame())
    assert gate.back_up("pode1", 0.5).status == C.REJECTED
    assert gate.wait("pode1", 60).status == C.REJECTED
    assert gate.back_up("pode2", 0.06).status == C.REJECTED
    assert gate.move_to("pode1", 3.0, 0.89).status == C.REJECTED
    assert gate.rl_escape("pode1").status == C.UNAVAILABLE
    assert gate.make_way("pode1", "pode9", C.PARKING).status == C.REJECTED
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
    assert gate.make_way("pode1", "pode2", C.PARKING).status == C.REJECTED
    assert gate.make_way("pode1", "pode3", C.PARKING).status == C.REJECTED


def test_clearance_sees_a_robot_behind():
    behind = Other("pode2", 0.8, 0.89, "IDLE", "IDLE", "", "", False)
    f = frame(others=(behind,))
    room = clearance(f.scene, f.pose)
    assert room["back"] == pytest.approx(0.2 - 0.17, abs=0.02)
    assert room["front"] > room["back"]


# ---- 부르는 때(사용자 지시 12-21): BLOCKED는 바로, 사람 앞은 3 s 뒤, RECOVERING 동안은 기다림 ----

def first_trigger_time(world):
    return next(e for e in world.events if e.code == "AGENT_TRIGGER")


def test_a_blocked_report_is_taken_at_once():
    world, _ = start(on())
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "BLOCKED_WAIT" in codes(world) or "AGENT_TRIGGER" in codes(world), 120.0)
    blocked_at = world.now
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 5.0)
    assert world.now - blocked_at < 1.0  # 3 s 제자리를 기다리지 않는다
    assert advisor.asked[0]["trigger"] == C.BLOCKED_NOW
    assert "reports BLOCKED" in first_trigger_time(world).detail


def test_a_person_in_front_waits_person_wait_s_then_is_taken():
    world, _ = start(on(), world_type=Kind)
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    since = []

    def blocked():
        m = world.traffic._robots["pode1"]
        if m.report.robot_state == "BLOCKED" and not since:
            since.append(world.now)
        return bool(since)
    assert world.run_until(blocked, 120.0)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 10.0)
    waited = world.now - since[0]
    assert world.traffic.params.person_wait_s - 0.6 <= waited <= world.traffic.params.person_wait_s + 1.0
    snap = advisor.asked[0]
    assert snap["trigger"] == C.BLOCKED_NOW and snap["blockers"][0]["kind"] == "person"


def test_while_the_robot_recovers_by_itself_the_agent_waits():
    world, _ = start(on(), world_type=Kind)
    world.kind, world.recovering = "object", True
    give(world, [])
    world.obstacles.append(EXPRESS_BOX)
    world.run(40.0)
    assert "AGENT_TRIGGER" not in codes(world)


# ---- 돌아가기 ----

def test_detour_marks_the_way_and_takes_another_route():
    world, _ = start(on())
    give(world, [(C.DETOUR, {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_ACT" in codes(world), 120.0)
    acted = codes(world).index("AGENT_ACT")
    after = codes(world)[acted:]
    assert "ZONE_MARKED_BLOCKED" in after and "REROUTE" in after
    m = world.traffic._robots["pode1"]
    ep = world.traffic._agent_book().eps.get("pode1")
    assert ep is None or ep.phase == "verifying"
    assert world.run_until(lambda: "AGENT_SOLVED" in codes(world) or "AGENT_HANDOFF" in codes(world), 120.0)
    assert m.available


def test_detour_after_a_plan_failure_without_a_goal_does_not_crash():
    world, _ = start(on())
    give(world, [(C.DETOUR, {})])
    traffic = world.traffic
    assert world.run_until(lambda: traffic._robots["pode1"].goal is not None, 30.0)
    m = traffic._robots["pode1"]
    route_left = m.route is not None and m.route.done < len(m.route.edges)
    assert route_left
    traffic._move_failed(m, "NAV_ABORTED")  # 길 찾기 실패: goal을 잊고 에이전트가 맡는다
    world.step()
    assert "AGENT_TRIGGER" in codes(world)
    world.run(2.0)
    assert "ZONE_MARKED_BLOCKED" in codes(world)


def test_detour_without_a_way_ahead_is_rejected():
    f = frame()
    assert FrozenGateway(f).detour("pode1").status == C.REJECTED
    f2 = replace(f, goal={"node": "X_E", "x": 1.5, "y": 0.9, "dest": "O"})
    assert FrozenGateway(f2).detour("pode1").status == C.ACCEPTED


# ---- 카메라 추적(vision/tracks) ----

def tracks(*items, frame_id="map", valid=True):
    return {"stamp": 0.0, "frame": frame_id, "valid": valid, "tracks": list(items)}


def person(x, y, vx=0.0, vy=0.0, valid=True):
    return {"id": 1, "kind": "person", "x": x, "y": y, "vx": vx, "vy": vy, "speed": math.hypot(vx, vy),
            "x2": x + 2 * vx, "y2": y + 2 * vy, "valid": valid, "age_s": 0.0, "samples": 9}


def test_people_near_reads_passing_and_standing_people_in_the_robot_frame():
    pose = (1.0, 0.9, 0.0)
    got = people_near(pose, {"pode1": (10.0, tracks(person(1.5, 0.9), person(1.4, 0.4, 0.0, 0.6)))}, 10.2)
    standing, passing = sorted(got, key=lambda p: p["speed"])
    assert standing["valid"] and not standing["moving"] and standing["in_way_now"] and standing["in_way_2s"]
    assert standing["ahead_m"] == pytest.approx(0.5) and standing["side_m"] == pytest.approx(0.0)
    assert passing["moving"] and not passing["in_way_now"]
    assert passing["x2"] == pytest.approx(1.4) and passing["y2"] == pytest.approx(1.6)


def test_people_near_marks_stale_or_odom_values_invalid_and_drops_far_ones():
    pose = (1.0, 0.9, 0.0)
    assert not people_near(pose, {"pode1": (8.0, tracks(person(1.5, 0.9)))}, 10.0)[0]["valid"]
    assert not people_near(pose, {"pode1": (10.0, tracks(person(1.5, 0.9), frame_id="odom"))}, 10.0)[0]["valid"]
    assert not people_near(pose, {"pode1": (10.0, tracks(person(1.5, 0.9, valid=False)))}, 10.0)[0]["valid"]
    assert people_near(pose, {"pode1": (10.0, tracks(person(4.5, 0.9)))}, 10.0) == ()
    bad = {"id": 2, "kind": "person", "x": float("nan"), "y": 0.0}
    assert people_near(pose, {"pode1": (10.0, tracks(bad))}, 10.0) == ()


def test_the_snapshot_carries_people_and_the_person_blocker_says_if_it_moves():
    f = replace(frame(), blocker={"x": 1.5, "y": 0.9, "kind": "person"},
                people=people_near((1.0, 0.9, 0.0), {"pode1": (0.0, tracks(person(1.52, 0.9)))}, 0.0))
    snap = snapshot(f)
    assert snap["people"][0]["kind"] == "person" and snap["people"][0]["valid"]
    assert snap["blockers"][0] == {**snap["blockers"][0], "kind": "person", "moving": False}
    assert situation_of(snap).blocker == "person:standing"


def test_tracks_are_ignored_when_the_switch_is_off():
    world, _ = from_work_to_outbound()
    world.traffic.agent_tracks("pode1", tracks(person(1.5, 0.9)))
    assert "_agent_bk" not in world.traffic.__dict__


class Watching(Facing):
    """보고마다 pode1의 카메라 추적으로 상자 자리의 서 있는 사람을 넣는다."""

    def report(self):
        super().report()
        self.traffic.agent_tracks("pode1", tracks(person(EXPRESS_BOX[0], EXPRESS_BOX[1])), self.now)


def test_the_robot_view_of_people_reaches_the_advisor():
    world, _ = start(on(), world_type=Watching)
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: advisor.asked, 120.0)
    near = [p for p in advisor.asked[0]["people"] if p["kind"] == "person"]
    assert near and near[0]["valid"] and not near[0]["moving"] and near[0]["in_way_now"]


# ---- Codex 검토(12-21) 지적을 고친 것 ----

def test_taking_a_robot_stops_its_running_goal():
    world, _ = start(on())
    give(world, [(C.WAIT, {"seconds": 2.0})], latency=2.0)
    world.obstacles.append(EXPRESS_BOX)
    m = world.traffic._robots["pode1"]
    cancels = []
    assert world.run_until(lambda: (cancels.append(len(world.sent(CancelCmd, "pode1"))) or True)
                           and "AGENT_TRIGGER" in codes(world), 120.0)
    assert m.goal is None  # 판단하는 동안 원래 goal이 로봇을 움직이지 않는다
    assert len(world.sent(CancelCmd, "pode1")) > cancels[-2]


def test_a_robot_that_moved_while_deciding_is_not_sent_the_stale_action():
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})], latency=1.0)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    backs = len(world.sent(RetreatCmd, "pode1"))
    bot = world.bots["pode1"]
    bot.x -= 0.10  # 판단하는 사이 밀려 움직였다
    world.report()
    assert world.run_until(lambda: "AGENT_RETRY" in codes(world) or "AGENT_HANDOFF" in codes(world), 5.0)
    assert len(world.sent(RetreatCmd, "pode1")) == backs
    detail = next(e.detail for e in world.events if e.code in ("AGENT_RETRY", "AGENT_HANDOFF"))
    assert "moved while deciding" in detail


def test_a_goal_failure_while_checking_is_counted_by_the_rules_on_handoff():
    world, _ = start(on())
    give(world, [(C.WAIT, {"seconds": 1.0})])
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    m = traffic._robots["pode1"]
    assert world.run_until(lambda: (traffic._agent_book().eps.get("pode1") is not None
                                    and traffic._agent_book().eps["pode1"].phase == "verifying"
                                    and m.goal is not None), 120.0)
    assert m.attempts == 0
    traffic._move_failed(m, "NAV_ABORTED")
    world.step()
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 20.0)
    assert m.attempts == 1 and "GOAL_RETRY" in codes(world)


def test_losing_the_robot_while_asking_hands_the_taken_failure_back():
    world = Seeing(starts={"pode1": "W", "pode2": "P-2", "pode3": "P-3"}, params=on())
    give(world, [(C.WAIT, {"seconds": 2.0})], latency=4.0)
    world.report()
    traffic = world.traffic
    m = traffic._robots["pode1"]
    assert world.call("OUTBOUND", "pode1")
    assert world.run_until(lambda: m.goal is not None, 10.0)
    traffic.on_move_result("pode1", m.goal.id, False, "NAV_ABORTED")
    world.step()
    assert "AGENT_TRIGGER" in codes(world) and m.attempts == 0
    m.health.fault = "TEST_FAULT"
    world.step()
    assert "AGENT_HANDOFF" in codes(world)
    assert m.attempts == 1  # 가로챈 실패를 룰이 센다


def test_losing_the_robot_while_acting_cancels_the_agent_goal():
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})])
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    m = traffic._robots["pode1"]
    assert world.run_until(lambda: m.goal is not None and m.goal.kind == "agent", 120.0)
    cancels = len(world.sent(CancelCmd, "pode1"))
    m.health.fault = "TEST_FAULT"
    world.step()
    assert m.goal is None or m.goal.kind != "agent"
    assert len(world.sent(CancelCmd, "pode1")) == cancels + 1


def _stop(traffic):
    traffic.on_run_mode("STOP")


def _pause(traffic):
    traffic.on_run_mode("PAUSE")


def _manual_hold(traffic):
    traffic.set_manual_hold("pode1", True)


def _mode_wait(traffic):
    traffic.set_mode_wait("pode1", True)


def _agent_moves(world):
    return len(world.sent(RetreatCmd, "pode1")) + len(world.sent(RelocalizeCmd, "pode1"))


@pytest.mark.parametrize("bar", [_stop, _pause, _manual_hold, _mode_wait])
@pytest.mark.parametrize("tool", [(C.BACK_UP, {"distance_m": 0.06}), (C.RELOCALIZE, {})])
def test_an_answer_that_comes_while_the_fleet_sends_no_goals_is_not_followed(bar, tool):
    world, _ = start(on())
    give(world, [tool] * 3, latency=2.0)
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    before = _agent_moves(world)
    bar(traffic)
    world.run(8.0)
    assert _agent_moves(world) == before
    assert "pode1" not in traffic._agent_book().eps


@pytest.mark.parametrize("bar", [_stop, _pause, _manual_hold, _mode_wait])
def test_no_next_try_follows_a_failed_one_while_the_fleet_sends_no_goals(bar):
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})] * 3)
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    m = traffic._robots["pode1"]
    assert world.run_until(lambda: m.goal is not None and m.goal.kind == "agent", 120.0)
    goal_id = m.goal.id
    before = _agent_moves(world)
    bar(traffic)
    if m.goal is not None:  # STOP만 가던 goal을 거둔다
        traffic._agent_result("pode1", goal_id, False, "NAV_ABORTED")
    world.run(8.0)
    assert _agent_moves(world) == before
    assert "pode1" not in traffic._agent_book().eps


@pytest.mark.parametrize("bar", [_pause, _manual_hold, _mode_wait])
def test_a_remembered_method_is_not_sent_at_once_while_the_fleet_sends_no_goals(bar):
    """기억에서 꺼낸 행동은 다음 틱을 기다리지 않고 나가므로, 틱의 검사만으로는 막지 못한다."""
    world, _ = start(on())
    give(world, [(C.BACK_UP, {"distance_m": 0.06})] * 3)
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    m, book = traffic._robots["pode1"], traffic._agent_book()
    assert world.run_until(lambda: m.goal is not None and m.goal.kind == "agent", 120.0)
    for run in ("r1", "r2"):
        book.memory.add(Record(run, "pode1", book.eps["pode1"].situation, "back_up:0.08", SOLVED, C.FROM_LLM, 0.0, 1.0))
    bar(traffic)
    before = len([c for c in traffic._out if isinstance(c, RetreatCmd)])
    traffic._agent_result("pode1", m.goal.id, False, "NAV_ABORTED")
    assert len([c for c in traffic._out if isinstance(c, RetreatCmd)]) == before
    assert "pode1" not in book.eps


def test_an_answer_after_the_time_limit_is_not_acted_on():
    world, _ = start(on())
    give(world, [("late", {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    backs = len(world.sent(RetreatCmd, "pode1"))
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 10.0)
    detail = next(e.detail for e in world.events if e.code == "AGENT_HANDOFF")
    assert detail.startswith(C.TIMEOUT)
    world.run(3.0)
    assert len(world.sent(RetreatCmd, "pode1")) == backs


def test_a_decision_that_ended_in_an_error_hands_off_even_with_an_accepted_tool():
    world, _ = start(on())
    give(world, [("error_after", {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    detail = next(e.detail for e in world.events if e.code == "AGENT_HANDOFF")
    assert detail.startswith(C.ERROR)
    assert "AGENT_ACT" not in codes(world)


def test_memory_is_kept_in_a_file_by_default(tmp_path, monkeypatch):
    assert load_params().agent_memory_path  # 기본은 파일(판을 넘어 모은다)
    monkeypatch.setenv("HOME", str(tmp_path))
    mem = Memory("~/agent_memory.jsonl")
    mem.add(Record("r1", "p", "k", "wait:2", SOLVED, C.FROM_LLM, 1.0))
    assert (tmp_path / "agent_memory.jsonl").exists()


def test_after_a_remembered_method_fails_the_next_choice_comes_from_the_advisor():
    world, _ = start(on())
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 4)
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    traffic = world.traffic
    book = traffic._agent_book()
    situation = book.eps["pode1"].situation
    for run in ("r1", "r2"):
        book.memory.add(Record(run, "pode1", situation, "back_up:0.06", SOLVED, C.FROM_LLM, 1.0))
        book.memory.add(Record(run, "pode1", situation, "wait:3", SOLVED, C.FROM_LLM, 1.0))
    m = traffic._robots["pode1"]
    traffic._agent_failed_try(m, book.eps["pode1"], world.now, "test")
    world.step()
    assert [e.detail for e in world.events if e.code == "AGENT_DECISION"][-1].startswith("memory")
    asked = len(advisor.asked)
    ep = book.eps["pode1"]
    traffic._agent_failed_try(m, ep, world.now, "remembered method did not solve it")
    assert world.run_until(lambda: len(advisor.asked) == asked + 1, STEADY_S + 0.5)  # 기억이 실패하면 다른 기억 대신 다시 묻는다


def test_a_normal_wait_at_the_end_of_checking_is_not_remembered_as_solved():
    world, _ = start(on())
    give(world, [(C.WAIT, {"seconds": 1.0})])
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    book = traffic._agent_book()
    assert world.run_until(lambda: (book.eps.get("pode1") is not None
                                    and book.eps["pode1"].phase == "verifying"), 120.0)
    traffic._agent_normal = lambda m, now: True  # 확인하는 동안 교통 대기처럼 정상으로 서 있다
    assert world.run_until(lambda: "pode1" not in book.eps, 30.0)
    assert "AGENT_SOLVED" not in codes(world) and "AGENT_RELEASED" in codes(world)
    assert not [r for r in book.memory.records if r.outcome == SOLVED]


def test_backing_up_checks_the_whole_body_not_only_the_centre_line():
    pose = (1.0, 0.3, 0.0)
    f = frame(pose=pose, held=("HALL",))
    assert f.site.zone_at(*pose[:2]) == "HALL"
    # 뒤 0.12 m, 옆 0.11 m의 작은 기둥(반지름 3 cm): 가운데 줄은 비지만 몸(0.085)은 0.12 m 물러나면 닿는다
    post = Other("post", 0.88, 0.41, "IDLE", "", "", "", False, (), 0.03)
    g = replace(f, others=(post,), scene=Scene(f.site, 0.085, [(post.x, post.y, post.body_m)]))
    assert clearance(g.scene, pose)["back"] >= 0.13
    assert FrozenGateway(g).back_up("pode1", 0.12).status == C.REJECTED
    assert FrozenGateway(g).back_up("pode1", 0.03).status == C.ACCEPTED  # 닿기 전까지는 된다


def test_backing_along_a_tight_lane_is_still_allowed():
    f = frame()  # 급행 가운데: 진열대 · 벽과 가까워도 나란히 물러나면 가까워지지 않는다
    assert FrozenGateway(f).back_up("pode1", 0.10).status == C.ACCEPTED


# ---- Codex 2차 검토(12-22) 지적을 고친 것 ----

class KindWatching(Kind):
    """kind는 unknown으로 보고하지만 카메라 추적에는 상자 자리에 서 있는 사람이 있다."""
    kind = "unknown"

    def report(self):
        super().report()
        self.traffic.agent_tracks("pode1", tracks(person(EXPRESS_BOX[0], EXPRESS_BOX[1])), self.now)


def _blocked_since(world):
    since = []

    def blocked():
        m = world.traffic._robots["pode1"]
        if m.report.robot_state == "BLOCKED" and not since:
            since.append(world.now)
        return bool(since)
    return since, blocked


def test_the_person_wait_starts_again_after_the_robot_recovers_by_itself():
    world, _ = start(on(), world_type=Kind)
    give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    since, blocked = _blocked_since(world)
    assert world.run_until(blocked, 120.0)
    world.run(1.0)
    world.recovering = True  # 사람 앞 1 s 뒤 로봇이 4 s 자가 복구
    world.run(4.0)
    assert "AGENT_TRIGGER" not in codes(world)
    world.recovering = False
    back = world.now
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 10.0)
    assert world.now - back >= world.traffic.params.person_wait_s - 0.6  # 앞 대기 시각을 잇지 않는다


def test_an_unknown_blocker_that_the_camera_sees_as_a_person_gets_the_person_wait():
    world, _ = start(on(), world_type=KindWatching)
    give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    since, blocked = _blocked_since(world)
    assert world.run_until(blocked, 120.0)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 10.0)
    assert world.now - since[0] >= world.traffic.params.person_wait_s - 0.6


def test_detour_does_not_back_out_into_a_robot_behind():
    world, _ = start(on())
    give(world, [(C.DETOUR, {})] * 4)
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    traffic._behind_on_the_way_back = lambda m: "pode2"  # 물러날 길 위에 다른 로봇
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world) or "REROUTE" in codes(world), 120.0)
    assert "REROUTE" not in codes(world) and "ZONE_MARKED_BLOCKED" not in codes(world)
    detail = " ".join(e.detail for e in world.events if e.code in ("AGENT_RETRY", "AGENT_HANDOFF"))
    assert "behind" in detail


def test_detour_marks_the_edge_of_the_goal_it_took_over():
    world, _ = start(on())
    give(world, [(C.DETOUR, {})])
    world.obstacles.append(EXPRESS_BOX)
    traffic = world.traffic
    m = traffic._robots["pode1"]
    seen = {}
    original = traffic._mark_blocked

    def spy(robot, now, point=None, last=None):
        seen["last"] = last
        return original(robot, now, point, last)
    traffic._mark_blocked = spy
    goal_edges = []
    assert world.run_until(lambda: (m.goal is not None and goal_edges.append(m.goal.edges) is None
                                    and False) or "AGENT_TRIGGER" in codes(world), 120.0)
    assert world.run_until(lambda: "last" in seen, 10.0)
    assert seen["last"] == goal_edges[-1]  # 맡을 때 취소한 goal의 끝까지 본다(첫 다리만이 아니라)


def test_a_second_failure_while_checking_is_counted_too():
    world = Facing(starts={"pode1": "W", "pode2": "P-2", "pode3": "P-3"}, params=on())
    give(world, [(C.WAIT, {"seconds": 1.0})])
    world.report()
    traffic = world.traffic
    m = traffic._robots["pode1"]
    assert world.call("OUTBOUND", "pode1")
    assert world.run_until(lambda: m.goal is not None, 10.0)
    traffic.on_move_result("pode1", m.goal.id, False, "NAV_ABORTED")  # 가로챈 첫 실패
    world.step()
    book = traffic._agent_book()
    assert world.run_until(lambda: (book.eps.get("pode1") is not None
                                    and book.eps["pode1"].phase == "verifying" and m.goal is not None), 30.0)
    traffic._move_failed(m, "NAV_ABORTED")  # 확인 중 둘째 실패
    world.step()
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 20.0)
    assert m.attempts == 2


def test_memory_skips_a_broken_line_and_a_write_failure_does_not_raise(tmp_path):
    good = Record("r1", "pode1", "k", "wait:2", SOLVED, C.FROM_LLM, 1.0)
    path = tmp_path / "m.jsonl"
    import json
    from dataclasses import asdict
    path.write_text(json.dumps(asdict(good)) + "\n" + '{"run_id": "r2", "rob' + "\n", encoding="utf-8")
    mem = Memory(path)
    assert mem.records == [good] and mem.broken == 1
    blocked = tmp_path / "file"
    blocked.write_text("x", encoding="utf-8")
    mem2 = Memory(blocked / "sub" / "m.jsonl")  # 부모가 파일이라 쓸 수 없다
    mem2.add(good)
    assert mem2.records == [good] and mem2.write_errors == 1


def test_a_memory_file_that_cannot_be_written_still_hands_off(tmp_path):
    blocked = tmp_path / "file"
    blocked.write_text("x", encoding="utf-8")
    world, _ = start(on(agent_memory_path=str(blocked / "m.jsonl")))
    give(world, [(C.WAIT, {"seconds": 1.0})])  # 기다려도 안 풀림 → 실패를 기억에 적음(쓰기 실패) → 다음 판단 없음 → 넘김
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    assert world.traffic._agent_book().memory.write_errors >= 1


def _hall_scene(*discs):
    f = frame(pose=(1.0, 0.3, 0.0), held=("HALL",))
    return Scene(f.site, 0.085, list(discs))


def test_sweep_never_lets_the_body_overlap_when_it_starts_just_clear():
    bare = _hall_scene()
    assert bare.gap((1.0, 0.3)) >= 0.05
    near = _hall_scene((1.0 - 0.118, 0.3, 0.03))  # 몸 가장자리에서 3 mm
    assert near.gap((1.0, 0.3)) == pytest.approx(0.003, abs=1e-6)
    assert not near.sweep_ok((1.0, 0.3), (0.996, 0.3))  # 1 mm 겹치는 데까지 가면 거절
    assert near.sweep_ok((1.0, 0.3), (1.05, 0.3))  # 멀어지는 것은 된다


def test_a_robot_along_a_shelf_may_drift_2_mm_but_not_towards_a_robot():
    """진열대에 나란히 붙어 선 몸(원으로는 4 cm 겹침)이 0.2도 기울어 물러난다(12-24 점검 H1 Z-2)."""
    site, at = load_fleet_map("v7"), (1.13, 0.709)

    def back(deg):
        return back_point((*at, math.radians(deg)), 0.15)
    alone = Scene(site, 0.085)
    assert not alone.sweep_ok(at, back(-0.2))  # 0.5 mm 다가가 거절했다
    assert alone.sweep_ok(at, back(-0.2), nearer=0.002)
    assert not alone.sweep_ok(at, back(-1.5), nearer=0.002)  # 4 mm 다가간다
    for x, ok in ((0.70, True), (0.83, False)):  # 진열대에 겹쳐 보인다고 뒤의 로봇에 다가가도 되는 것은 아니다
        assert Scene(site, 0.085, [(x, 0.709, 0.085)]).sweep_ok(at, back(0.0), nearer=0.002) is ok


def test_sweep_does_not_let_an_overlapping_body_go_deeper():
    deep = _hall_scene((1.0 - 0.111, 0.3, 0.03))  # 이미 4 mm 겹침
    assert deep.gap((1.0, 0.3)) == pytest.approx(-0.004, abs=1e-6)
    assert not deep.sweep_ok((1.0, 0.3), (0.998, 0.3))
    assert deep.sweep_ok((1.0, 0.3), (1.05, 0.3))



# ---- 사용자 지시(12-22 여섯째) 가 · 라 · 마 ----

def test_the_person_wait_starts_again_after_a_while_the_robot_could_not_be_taken():
    world, _ = start(on(), world_type=Kind)
    give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    since, blocked = _blocked_since(world)
    assert world.run_until(blocked, 120.0)
    world.run(1.0)
    traffic = world.traffic
    traffic._agent_may_start = lambda m, now: False  # 자세 찾기처럼 맡을 수 없는 동안
    world.run(2.5)
    del traffic._agent_may_start
    back = world.now
    assert "AGENT_TRIGGER" not in codes(world)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 10.0)
    assert world.now - back >= traffic.params.person_wait_s - 0.6  # 끊기기 전 대기 시각을 잇지 않는다


class Crowd(Kind):
    """로봇은 종류를 모르고(unknown), 카메라 추적에는 로봇 뒤의 더 가까운 사람 여섯과 앞의 사람 하나가 있다."""
    kind = "unknown"

    def report(self):
        super().report()
        bot = self.bots["pode1"]
        behind = [person(bot.x - (0.10 + 0.01 * k) * math.cos(bot.yaw), bot.y - (0.10 + 0.01 * k) * math.sin(bot.yaw))
                  for k in range(6)]
        self.traffic.agent_tracks("pode1", tracks(*behind, person(EXPRESS_BOX[0], EXPRESS_BOX[1])), self.now)


def test_a_person_ahead_is_found_even_behind_six_nearer_tracks():
    world, _ = start(on(), world_type=Crowd)
    advisor = give(world, [(C.WAIT, {"seconds": 2.0})] * 5)
    world.obstacles.append(EXPRESS_BOX)
    since, blocked = _blocked_since(world)
    assert world.run_until(blocked, 120.0)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 10.0)
    assert world.now - since[0] >= world.traffic.params.person_wait_s - 0.6
    frame_ = world.traffic._agent_book().eps["pode1"].gate.frame
    assert (EXPRESS_BOX[0], EXPRESS_BOX[1]) in [d[:2] for d in frame_.scene.discs]  # 도구 검사도 앞사람을 안다
    assert len(advisor.asked[0]["people"]) == 6  # 모델에 보내는 것만 자른다


def test_memory_skips_only_the_line_with_broken_bytes(tmp_path):
    import json
    from dataclasses import asdict
    one, two = (Record(r, "pode1", "k", "wait:2", SOLVED, C.FROM_LLM, 1.0) for r in ("r1", "r2"))
    path = tmp_path / "m.jsonl"
    path.write_bytes(json.dumps(asdict(one)).encode() + b"\n" + b'{"run_id": "\xff\xfe"}\n'
                     + json.dumps(asdict(two)).encode() + b"\n")
    mem = Memory(path)
    assert mem.records == [one, two] and mem.broken == 1
    assert mem.trusted("k") == "wait:2"


def test_memory_after_a_cut_last_line_starts_a_new_line(tmp_path):
    path = tmp_path / "m.jsonl"
    path.write_bytes(b'{"run_id": "r0", "rob')  # 쓰다가 전원이 꺼진 끝 줄(줄 끝 없음)
    rec = Record("r1", "pode1", "k", "wait:2", SOLVED, C.FROM_LLM, 1.0)
    Memory(path).add(rec)
    again = Memory(path)
    assert again.records == [rec] and again.broken == 1


def test_an_answer_that_ends_after_the_handoff_moves_nothing():
    """비동기(실제 관제와 같은 길): 시한을 넘겨 룰로 넘긴 뒤 늦게 끝난 판단은 명령을 내지 않는다."""
    import threading
    import time as wall
    world, _ = start(on(agent_sync=False, agent_timeout_s=0.3))
    let_go, answered = threading.Event(), []

    class Slow:
        def __init__(self, dispatch):
            self.dispatch = dispatch

        def decide(self, snapshot):
            let_go.wait(20.0)
            answered.append(self.dispatch.back_up(snapshot["robot"], 0.06))
            return C.Decision(C.FROM_FAKE, C.Action(C.BACK_UP, {"distance_m": 0.06}), answered[-1], calls=1)
    book = world.traffic._agent_book()
    book.runner = Runner(Slow, sync=False)
    world.obstacles.append(EXPRESS_BOX)
    try:
        assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
        book.eps["pode1"].look[1].result(20.0)  # 세계 시간이 벽시계보다 빨리 가므로, 물을 상태가 나온 뒤에 이어 간다
        assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
        assert next(e.detail for e in world.events if e.code == "AGENT_HANDOFF").startswith(C.TIMEOUT)
        backs = len(world.sent(RetreatCmd, "pode1"))
        let_go.set()
        end = wall.monotonic() + 5.0
        while not answered and wall.monotonic() < end:
            wall.sleep(0.01)
        assert answered and not answered[0].ok  # 닫힌 판단은 거절된다
        world.run(1.0)
        assert "AGENT_ACT" not in codes(world) and len(world.sent(RetreatCmd, "pode1")) == backs
    finally:
        let_go.set()
        world.traffic.close_agent()


def test_the_advisor_is_started_before_the_first_question():
    import threading
    import time as wall
    made, up = [], threading.Event()

    class Slow:
        def __init__(self, dispatch):
            wall.sleep(0.5)  # 꾸러미 읽기 · 도구 서버 열기
            made.append(self)
            up.set()

        def decide(self, snapshot):
            return C.Decision(C.FROM_FAKE, handoff=C.ERROR)
    runner = Runner(Slow)
    try:
        runner.warm()
        assert up.wait(5.0)
        start = wall.monotonic()
        runner.ask("pode1", FrozenGateway(frame()), {"robot": "pode1"}).result(timeout=5.0)
        assert wall.monotonic() - start < 0.4 and len(made) == 1  # 다시 띄우지 않는다
    finally:
        runner.close()


def test_an_advisor_that_comes_up_after_the_close_is_closed_too():
    import threading
    begun, go, closed = threading.Event(), threading.Event(), threading.Event()

    class Late:
        def __init__(self, dispatch):
            begun.set()
            go.wait(5.0)

        def close(self):
            closed.set()
    runner = Runner(Late)
    runner.warm()
    assert begun.wait(5.0)
    runner.close()
    go.set()
    assert closed.wait(5.0)


def test_open_agent_does_nothing_when_off():
    world = start()[0]
    world.traffic.open_agent()
    assert "_agent_bk" not in world.traffic.__dict__


# ---- 판단을 로봇에서 도는 에이전트에 묻기(agent_on_robot) ----
def robot_side(world, plan, latency=0.0):
    """관제의 글 통로에 로봇 쪽 일꾼을 잇는다. 돌려준 사전의 cut을 켜면 로봇 쪽 글이 사라진다."""
    link = {"cut": False, "asked": []}
    deliver = world.traffic.agent_link(lambda robot, text: link["cut"] or link["agent"].on_message(text))

    def make(gateway):
        inner = Scripted(gateway, plan, latency)

        class Far:
            source = C.FROM_FAKE
            close = staticmethod(lambda: None)

            def decide(self, snapshot, timeout_s=None):
                link["asked"].append(snapshot)
                return inner.decide(snapshot)
        return Far()
    link["agent"] = RobotAgent("pode1", make, lambda text: link["cut"] or deliver("pode1", text))
    link["agent"].warm()
    end = time.monotonic() + 5.0
    while not world.traffic._agent_book().desk.alive("pode1") and time.monotonic() < end:
        link["agent"].hello()
        time.sleep(0.01)
    world.traffic._agent_book().desk.alive_s = 1e9  # 세계 시간은 벽시계보다 빨리 간다: 끊김은 cut으로만 본다
    return link


def test_agent_on_robot_is_empty_in_the_shipped_params():
    assert load_params().agent_on_robot == ""
    world, _ = start(on())
    assert world.traffic.agent_robots() == ()


def test_a_robot_with_its_own_agent_gets_out():
    world, _ = start(on(agent_on_robot="pode1"))
    link = robot_side(world, [(C.DETOUR, {})])
    world.obstacles.append(EXPRESS_BOX)
    try:
        assert world.run_until(lambda: "AGENT_SOLVED" in codes(world), 200.0)
        assert [a["robot"] for a in link["asked"]] == ["pode1"] and "AGENT_HANDOFF" not in codes(world)
    finally:
        world.traffic.close_agent()


def test_the_fleet_still_checks_what_the_robot_asks_for():
    world, _ = start(on(agent_on_robot="pode1"))
    link = robot_side(world, [(C.BACK_UP, {"distance_m": 9.0})])
    world.obstacles.append(EXPRESS_BOX)
    try:
        assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
        assert link["asked"] and "AGENT_ACT" not in codes(world)
    finally:
        world.traffic.close_agent()


def test_a_cut_link_ends_in_the_rule_recovery():
    world, _ = start(on(agent_on_robot="pode1", agent_timeout_s=0.5))
    link = robot_side(world, [(C.BACK_UP, {"distance_m": 0.1})] * 5)
    link["cut"] = True
    world.obstacles.append(EXPRESS_BOX)
    try:
        assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
        assert "AGENT_ACT" not in codes(world)
        assert world.run_until(lambda: "ZONE_MARKED_BLOCKED" in codes(world), 120.0), "the rules took over"
    finally:
        world.traffic.close_agent()


def test_the_log_names_the_model_only_when_that_model_was_asked():
    world, _ = start(on(agent_model="a-model"))
    m = world.traffic._robots["pode1"]
    assert [world.traffic._agent_model(m, C.Decision(s, calls=n)) for s, n in ((C.FROM_LLM, 1), (C.FROM_LLM, 0), (C.FROM_FAKE, 1), (C.FROM_MEMORY, 0))] == ["a-model", "", "", ""]


# ---- 판단 기록(agent_log_path, 12-24): 보낸 상태 · 거절된 도구와 까닭이 모두 남는다 ----
def _rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def test_every_decision_is_written_with_what_was_sent_and_why_a_tool_was_refused(tmp_path):
    path = tmp_path / "log" / "agent.jsonl"
    world, _ = start(on(agent_log_path=str(path)))
    advisor = give(world, [(C.BACK_UP, {"distance_m": 0.9}), (C.WAIT, {"seconds": 1.0})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    rows = _rows(path)
    first = next(r for r in rows if r["what"] == "decision")
    assert first["sent"] == json.loads(json.dumps(advisor.asked[0], default=str)) and first["robot"] == "pode1"
    assert first["tools"][0]["result"] == C.REJECTED and first["tools"][0]["why"] and first["chosen"] is None
    told = [e.detail for e in world.events if e.code == C.EV_REFUSED]
    assert told and first["tools"][0]["why"] in told[0] and "0.9" in told[0]
    near = first["near"]  # 그때의 로봇 지도도 남아, 관제 검사를 나중에 그대로 다시 할 수 있다
    lmap = LethalMap(near["res"], near["ox"], near["oy"], near["width"], near["height"], frozenset(near["cells"]), at=near["at"])
    again = NearView(LocalMap(lmap, tuple(near["tf"])), first["pose"], world.traffic.site)
    assert again.clearance()["back"] == pytest.approx(first["sent"]["clearance_m"]["back"], abs=0.02)


def test_an_answer_past_the_limit_is_written_too(tmp_path):
    path = tmp_path / "agent.jsonl"
    world, _ = start(on(agent_log_path=str(path)))
    give(world, [("late", {})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    row = next(r for r in _rows(path) if r["what"] == "decision")
    assert row["handoff"] == C.TIMEOUT and "came after" in row["note"] and row["sent"]["robot"] == "pode1"
    assert row["tools"][0]["result"] == C.ACCEPTED  # 늦게 받은 도구도 남는다(따르지는 않는다)


def test_a_failed_try_is_written_with_its_reason(tmp_path):
    path = tmp_path / "agent.jsonl"
    world, _ = start(on(agent_log_path=str(path)))
    give(world, [(C.WAIT, {"seconds": 1.0})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    row = next(r for r in _rows(path) if r["what"] == "try_failed")
    assert row["chosen"]["tool"] == C.WAIT and row["why"]


def test_a_log_that_cannot_be_written_does_not_stop_the_recovery(tmp_path):
    (tmp_path / "file").write_text("x", encoding="utf-8")
    world, _ = start(on(agent_log_path=str(tmp_path / "file" / "a.jsonl")))
    give(world, [(C.WAIT, {"seconds": 1.0})])
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 120.0)
    assert world.traffic._agent_book().log.write_errors >= 1
