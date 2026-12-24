"""물을 상태를 계산하는 동안 관제가 멈추지 않는가(12-25 두 대 장면: 틱 안에서 3.0 ~ 3.5초 계산하는 사이 모든 로봇의 소식이 끊긴 것으로 보아
C1 · C3 · C4가 답을 듣기도 전에 로봇을 놓았다. results/2026-12-24/two_pode 7절)."""
import threading
import time as wall

import pytest
from fleet_core.agent_recovery import contract as C
from fleet_core.agent_recovery.runner import Runner
from fleet_core.agent_recovery.view import snapshot
from fleet_core.traffic.zone import agent_watch
from test_agent_watch import EXPRESS_BOX, Facing, Scripted, codes, on, start

HELD_S = 20.0  # 시험이 잘못돼도 뒤 스레드가 풀려나는 시간


class Slow:
    """상태 계산을 go가 켜질 때까지 붙들어 둔다."""

    def __init__(self):
        self.go, self.begun, self.thread, self.frames, self.broken = threading.Event(), threading.Event(), None, [], False

    def __call__(self, frame):
        self.thread = threading.current_thread()
        self.frames.append(frame)
        self.begun.set()
        assert self.go.wait(HELD_S)
        return {}["no such key"] if self.broken else snapshot(frame)


@pytest.fixture
def looking(monkeypatch):
    """막힌 로봇의 상태를 뒤에서 계산하는 중인 세계."""
    slow = Slow()
    monkeypatch.setattr(agent_watch, "snapshot", slow)
    world, _ = start(on(agent_sync=False), world_type=Facing)
    book, made = world.traffic._agent_book(), []

    def factory(dispatch):
        made.append(Scripted(dispatch, [(C.WAIT, {"seconds": 1.0})] * 3))
        return made[0]
    book.runner = Runner(factory, sync=False)
    book.runner._get()
    world.obstacles.append(EXPRESS_BOX)
    assert world.run_until(lambda: "AGENT_TRIGGER" in codes(world), 120.0)
    yield world, made[0], slow
    slow.go.set()
    world.traffic.close_agent()


def until(world, done, wall_s=5.0):
    end = wall.monotonic() + wall_s
    while not done() and wall.monotonic() < end:
        world.step()
        wall.sleep(0.02)  # 세계 시간이 계산보다 너무 앞서 가지 않게
    return done()


def test_the_fleet_keeps_ticking_while_the_state_is_worked_out(looking):
    world, advisor, slow = looking
    assert slow.begun.wait(5.0) and slow.thread is not threading.main_thread()
    world.run(4.0)  # 통신 끊김 기준(3초)보다 길어도 로봇을 놓지 않는다
    assert "AGENT_HANDOFF" not in codes(world) and "COMM_LOST" not in codes(world) and not advisor.asked
    ep = world.traffic._agent_book().eps["pode1"]
    slow.go.set()
    assert until(world, lambda: advisor.asked) and len(slow.frames) == 1
    assert ep.asked_at > slow.frames[0].near.local.lmap.at + 3.5  # 답의 시한은 모델에 물은 때부터 센다
    assert until(world, lambda: "AGENT_ACT" in codes(world))


def test_a_robot_let_go_meanwhile_is_not_asked_about(looking):
    world, advisor, slow = looking
    t, m = world.traffic, world.traffic._robots["pode1"]
    t._agent_drop(m, t._agent_book().eps["pode1"], world.now, "test")
    slow.go.set()
    for _ in range(50):
        world.step()
        wall.sleep(0.002)
    assert not advisor.asked


def test_when_the_state_cannot_be_worked_out_the_rules_take_over(looking):
    world, advisor, slow = looking
    slow.broken = True
    slow.go.set()
    assert until(world, lambda: "AGENT_HANDOFF" in codes(world)) and not advisor.asked
    assert "KeyError" in next(e.detail for e in world.events if e.code == "AGENT_HANDOFF")


def test_a_state_that_never_comes_ends_at_the_deadline(looking):
    world, advisor, slow = looking
    assert world.run_until(lambda: "AGENT_HANDOFF" in codes(world), 14.0) and not advisor.asked
    assert next(e.detail for e in world.events if e.code == "AGENT_HANDOFF").startswith(C.TIMEOUT)


def test_after_a_pause_it_looks_again_before_it_asks(looking, monkeypatch):
    """원래 goal이 살아 있는 채 PAUSE가 걸리면 놓지 않고, 풀린 뒤의 모습으로 묻는다."""
    world, advisor, slow = looking
    t, m = world.traffic, world.traffic._robots["pode1"]
    ep = t._agent_book().eps["pode1"]
    slow.go.set()
    ep.look[1].result(5.0)
    monkeypatch.setattr(type(t), "running", False)
    t._agent_poll(m, ep, world.now)
    assert ep.look is None and t._agent_book().eps["pode1"] is ep
    t._agent_poll(m, ep, world.now)
    assert not advisor.asked and ep.look is None
    monkeypatch.setattr(type(t), "running", True)
    assert until(world, lambda: advisor.asked) and len(slow.frames) == 2


def test_two_robots_are_looked_at_without_waiting_for_an_answer():
    """상태 계산은 판단과 따로 줄을 선다: 한 로봇의 답을 기다리는 동안에도 다른 로봇의 상태가 나온다."""
    let_go = threading.Event()

    class Waits:
        def decide(self, snap):
            let_go.wait(HELD_S)
            return C.Decision(C.FROM_FAKE)
    runner = Runner(lambda d: Waits(), sync=False)
    try:
        class Gate:
            def close(self):
                pass
        job = runner.ask("pode1", Gate(), {})
        assert runner.look(lambda: 7).result(5.0) == 7 and not job.done()
    finally:
        let_go.set()
        runner.close()
