"""로봇에서 도는 에이전트(agent_recovery/remote.py): 묻기 · 도구 호출 · 끊김. ROS · strands 없이 두 쪽을 글로 잇는다."""
import json
import threading
import time

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.remote import RemoteDesk, RobotAgent, Routed, call_tool

SNAP = {"robot": "pode1", "trigger": C.STILL, "pose": {"x": 1.0, "y": 0.5}}


class Gate:
    """관제 검사 대역: reject에 든 도구는 거절."""

    def __init__(self, reject=()):
        self.reject, self.calls = set(reject), []

    def __getattr__(self, tool):
        if tool not in C.TOOLS:
            raise AttributeError(tool)

        def act(robot, *args):
            self.calls.append((tool, robot, args))
            return C.ActionResult(C.REJECTED, "no room") if tool in self.reject else C.ActionResult(C.ACCEPTED, "ok")
        return act


class Brain:
    """로봇의 Advisor 대역: plan의 도구를 차례로 부르고, 받아들여지면 끝낸다."""

    def __init__(self, gateway, plan, delay_s=0.0):
        self.gateway, self.plan, self.delay_s, self.source = gateway, plan, delay_s, C.FROM_FAKE

    def decide(self, snapshot, timeout_s=None):
        time.sleep(self.delay_s)
        for tool, args in self.plan:
            result = getattr(self.gateway, tool)(snapshot["robot"], *args)
            if result.ok:
                return C.Decision(self.source, C.Action(tool, {}), result, calls=1, input_tokens=100,
                                  output_tokens=20, cost_usd=0.01, note="the back is free")
        return C.Decision(self.source, handoff=C.NO_ACTION, calls=1)

    def close(self):
        pass


class Wire:
    """두 쪽을 잇는 통신 대역. cut이면 양쪽 글이 모두 사라진다."""

    def __init__(self, plan, gate=None, timeout_s=1.0, delay_s=0.0, start=True):
        self.gate, self.cut, self.down, self.up = gate or Gate(), False, [], []
        self.desk = RemoteDesk(self.gate, timeout_s=timeout_s, send=self._to_robot)
        self.agent = RobotAgent("pode1", lambda gw: Brain(gw, plan, delay_s), self._to_fleet)
        self.agent.warm()
        deadline = time.monotonic() + 2.0
        while start and not self.desk.alive("pode1") and time.monotonic() < deadline:
            self.agent.hello()
            time.sleep(0.01)

    def _to_robot(self, robot, text):
        self.down.append(json.loads(text))
        if not self.cut:
            self.agent.on_message(text)

    def _to_fleet(self, text):
        self.up.append(json.loads(text))
        if not self.cut:
            threading.Thread(target=self.desk.deliver, args=("pode1", text)).start()


def test_an_accepted_tool_comes_back_as_the_decision():
    w = Wire([(C.BACK_UP, (0.1,))])
    d = w.desk.decide(SNAP)
    assert w.gate.calls == [(C.BACK_UP, "pode1", (0.1,))]
    assert (d.source, d.action, d.handoff) == (C.FROM_FAKE, C.Action(C.BACK_UP, {"distance_m": 0.1}), "")
    assert (d.calls, d.input_tokens, d.note) == (1, 100, "the back is free")
    assert w.desk.ledger.to_dict()["calls"] == 1


def test_a_rejected_tool_lets_the_robot_choose_once_more():
    w = Wire([(C.MOVE_TO, (0.6, 0.4)), (C.BACK_UP, (0.1,))], Gate(reject=[C.MOVE_TO]))
    d = w.desk.decide(SNAP)
    assert [c[0] for c in w.gate.calls] == [C.MOVE_TO, C.BACK_UP] and d.action.tool == C.BACK_UP


def test_no_agent_on_the_robot_hands_over_at_once():
    w = Wire([(C.BACK_UP, (0.1,))], start=False)
    t0 = time.monotonic()
    d = w.desk.decide(SNAP)
    assert d.handoff == C.ERROR and "pode1" in d.note and time.monotonic() - t0 < 0.2
    assert not w.down


def test_a_robot_that_went_silent_is_not_asked():
    w = Wire([(C.BACK_UP, (0.1,))])
    w.desk.alive_s = 0.05
    time.sleep(0.1)
    assert not w.desk.alive("pode1") and w.desk.decide(SNAP).handoff == C.ERROR


def test_a_link_cut_after_the_question_times_out_without_an_action():
    w = Wire([(C.BACK_UP, (0.1,))], timeout_s=0.6, delay_s=0.1)
    threading.Timer(0.05, lambda: setattr(w, "cut", True)).start()
    t0 = time.monotonic()
    d = w.desk.decide(SNAP)
    assert d.handoff == C.TIMEOUT and d.action is None and not w.gate.calls
    assert 0.55 < time.monotonic() - t0 < 0.9
    assert w.up[-1]["type"] != "hello", "the robot did think and call the fleet; only the link was cut"


def test_a_link_cut_after_acceptance_keeps_the_accepted_action():
    w = Wire([(C.BACK_UP, (0.1,))])
    w.agent._send, send = (lambda text: send(text) if json.loads(text)["type"] != "decision" else None), w.agent._send
    d = w.desk.decide(SNAP)
    assert d.action == C.Action(C.BACK_UP, {"distance_m": 0.1}) and d.handoff == ""


def test_late_messages_of_a_closed_question_do_nothing():
    w = Wire([(C.BACK_UP, (0.1,))])
    w.desk.decide(SNAP)
    old = w.down[0]["id"]
    n = len(w.gate.calls)
    w.desk.deliver("pode1", json.dumps({"v": 1, "type": "tool", "id": old, "n": 9, "tool": C.WAIT, "args": {"seconds": 3}}))
    time.sleep(0.05)
    assert len(w.gate.calls) == n


def test_another_robot_cannot_answer_for_the_asked_one():
    w = Wire([(C.WAIT, (3.0,))], delay_s=0.15)
    box = {}
    t = threading.Thread(target=lambda: box.update(d=w.desk.decide(SNAP)))
    t.start()
    time.sleep(0.05)
    w.desk.deliver("pode2", json.dumps({"v": 1, "type": "tool", "id": w.down[0]["id"], "n": 1,
                                        "tool": C.BACK_UP, "args": {"distance_m": 0.1}}))
    t.join()
    assert [c[0] for c in w.gate.calls] == [C.WAIT]


@pytest.mark.parametrize("text", ["", "[]", "{", '{"v": 1}', '{"v": 2, "type": "hello"}', '{"v": 1, "type": "tool"}', "null"])
def test_broken_messages_are_dropped_on_both_sides(text):
    w = Wire([(C.BACK_UP, (0.1,))])
    w.desk.deliver("pode1", text)
    w.agent.on_message(text)
    assert w.desk.decide(SNAP).action.tool == C.BACK_UP


@pytest.mark.parametrize("tool, args", [
    ("cmd_vel", {}), (C.BACK_UP, {}), (C.BACK_UP, {"distance_m": "far"}), (C.BACK_UP, {"distance_m": float("nan")}),
    (C.BACK_UP, {"distance_m": 0.1, "speed": 1}), (C.MOVE_TO, {"x": 1.0}), (C.WAIT, {"seconds": True}),
    (C.MAKE_WAY, {"other_robot": 3, "to": C.PARKING}), (C.MAKE_WAY, {"other_robot": "pode2"}), (C.BACK_UP, None),
])
def test_a_call_that_is_not_a_known_tool_never_reaches_the_fleet_check(tool, args):
    gate = Gate()
    assert call_tool(gate, "pode1", tool, args).status == C.REJECTED and not gate.calls


def test_the_robot_may_try_three_tools_and_no_more():
    w = Wire([(C.MOVE_TO, (0.6, 0.4)), (C.BACK_UP, (0.1,)), (C.BACK_UP, (0.05,)), (C.WAIT, (3.0,))], Gate(reject=[C.MOVE_TO, C.BACK_UP]))
    d = w.desk.decide(SNAP)
    assert [c[0] for c in w.gate.calls] == [C.MOVE_TO, C.BACK_UP, C.BACK_UP] and d.action is None and d.handoff == C.NO_ACTION


def test_only_the_named_robots_use_their_own_agent():
    w = Wire([(C.BACK_UP, (0.1,))])
    made = []

    def local():
        made.append(1)
        return Brain(w.gate, [(C.WAIT, (2.0,))])
    routed = Routed(("pode1",), w.desk, local)
    assert routed.decide(SNAP).action.tool == C.BACK_UP and not made
    assert routed.decide({**SNAP, "robot": "pode2"}).calls == 1 and made == [1]


def test_a_robot_whose_agent_cannot_start_says_so():
    sent = []

    def broken(gw):
        raise ImportError("no strands")
    agent = RobotAgent("pode1", broken, lambda text: sent.append(json.loads(text)))
    agent.warm()
    time.sleep(0.05)
    agent.hello()
    assert sent[-1]["ready"] is False and "strands" in sent[-1]["note"]
    desk = RemoteDesk(Gate(), send=lambda *a: None)
    desk.deliver("pode1", json.dumps(sent[-1]))
    assert not desk.alive("pode1") and "strands" in desk.decide(SNAP).note


def test_a_late_call_of_an_older_question_is_not_taken_for_the_new_one():
    """앞 판단이 아직 도는데 새 물음이 왔다: 앞 상태를 보고 고른 도구가 새 물음의 답으로 가면 안 된다."""
    sent, begun, go, results = [], threading.Event(), threading.Event(), []

    def make(gateway):
        class Slow:
            source = C.FROM_FAKE

            def decide(self, snapshot, timeout_s=None):
                if snapshot["trigger"] == "old":
                    begun.set()
                    go.wait(5.0)
                    results.append(gateway.back_up("pode1", 0.1))
                return C.Decision(self.source, handoff=C.NO_ACTION)

            def close(self):
                pass
        return Slow()
    agent = RobotAgent("pode1", make, lambda text: sent.append(json.loads(text)))
    agent._start()

    def ask(ask_id, trigger):
        agent.on_message(json.dumps({"v": 1, "type": "ask", "id": ask_id, "timeout_s": 5.0,
                                     "snapshot": {"robot": "pode1", "trigger": trigger}}))
    ask("a", "old")
    assert begun.wait(5.0)
    ask("b", "new")
    go.set()
    end = time.monotonic() + 5.0
    while not any(m["type"] == "decision" and m["id"] == "b" for m in sent) and time.monotonic() < end:
        time.sleep(0.01)
    agent.close()
    assert not [m for m in sent if m["type"] == "tool"] and results[0].status == C.REJECTED
