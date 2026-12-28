# ---- 판단을 뒤 스레드에서 돌리는 일꾼, 에이전트가 쥔 오래 사는 도구 창구(Dispatch) ----
# 에이전트(advisor.Advisor)는 판(프로세스)마다 하나다. 도구는 Dispatch를 부르고, Dispatch는 그 로봇의 지금 판단 창구
# (view.FrozenGateway)로 넘긴다. 판단이 닫히면 늦게 온 도구 호출은 거절된다.
from __future__ import annotations

import logging
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor

from .contract import ERROR, REJECTED, ActionResult, Decision

_log = logging.getLogger(__name__)


class Dispatch:
    def __init__(self):
        self._lock = threading.Lock()
        self._open: dict = {}

    def open(self, robot: str, gate) -> None:
        with self._lock:
            self._open[robot] = gate

    def close(self, robot: str, gate) -> None:
        gate.close()
        with self._lock:
            if self._open.get(robot) is gate:
                del self._open[robot]

    def _gate(self, robot: str):
        with self._lock:
            return self._open.get(robot)

    def _call(self, robot: str, name: str, *args) -> ActionResult:
        gate = self._gate(robot)
        if gate is None:
            return ActionResult(REJECTED, f"no open decision for {robot}")
        return getattr(gate, name)(robot, *args)

    def back_up(self, robot, distance_m):
        return self._call(robot, "back_up", float(distance_m))

    def move_to(self, robot, x, y):
        return self._call(robot, "move_to", float(x), float(y))

    def drive(self, robot, steps):
        return self._call(robot, "drive", str(steps))

    def wait(self, robot, seconds):
        return self._call(robot, "wait", float(seconds))

    def make_way(self, robot, other, to, *steps):
        return self._call(robot, "make_way", str(other), str(to), *map(str, steps))

    def relocalize(self, robot):
        return self._call(robot, "relocalize")

    def rl_escape(self, robot):
        return self._call(robot, "rl_escape")

    def detour(self, robot):
        return self._call(robot, "detour")

    def test_moves(self, robot, candidates) -> str:
        """후보를 계산만 해 본다(agent_facts): 도구의 결과가 아니라 글을 돌려준다."""
        gate = self._gate(robot)
        return f"no open decision for {robot}" if gate is None else gate.test_moves(robot, candidates)


class Runner:
    """advisor_factory(dispatch) -> decide(snapshot)와 close()가 있는 것.
    sync면 ask가 그 자리에서 판단을 끝낸다(머리 없는 시험: 걸린 벽시계 시간은 Decision.latency_s에 남는다)."""

    def __init__(self, advisor_factory, sync: bool = False):
        self.dispatch = Dispatch()
        self._factory, self._advisor, self._sync = advisor_factory, None, sync
        self._pool = None if sync else ThreadPoolExecutor(max_workers=1, thread_name_prefix="agent")
        # 물을 상태를 계산하는 일꾼. 판단과 따로 두어, 한 로봇의 답을 기다리는 동안에도 다른 로봇의 상태가 나온다
        self._eyes = None if sync else ThreadPoolExecutor(max_workers=1, thread_name_prefix="agent_look")
        self._broken, self._closed = "", False

    def warm(self) -> None:
        """에이전트를 일꾼 스레드에서 미리 띄운다: 꾸러미 읽기와 도구 서버 열기에 몇 초가 들어, 처음 부를 때 띄우면 첫 판단이 시한을 넘긴다."""
        if self._pool is not None:
            self._pool.submit(self._get)

    def look(self, work) -> Future:
        """물을 상태를 만드는 work()를 관제 틱 밖에서 돌린다: 지도 여러 장을 보면 1 ~ 3초가 들어, 틱 안에서 하면 그동안 모든 로봇의 소식이 끊긴 것으로 보인다."""
        if self._eyes is not None:
            return self._eyes.submit(work)
        done: Future = Future()
        try:
            done.set_result(work())
        except Exception as exc:
            done.set_exception(exc)
        return done

    def _get(self):
        if self._advisor is None and not self._broken:
            try:
                self._advisor = self._factory(self.dispatch)
            except Exception as exc:  # 패키지가 없거나 설정이 틀렸다: 룰 복구가 맡는다
                self._broken = f"{type(exc).__name__}: {exc}"
                _log.warning("agent recovery advisor could not start: %s", self._broken)
            if self._closed:  # 띄우는 사이 관제가 닫혔다
                self._close_advisor()
        return self._advisor

    def _decide(self, snapshot: dict) -> Decision:
        start = time.monotonic()
        advisor = self._get()
        if advisor is None:
            return Decision(source="", handoff=ERROR, note=self._broken[:200])
        try:
            decision = advisor.decide(snapshot)
        except Exception as exc:
            decision = Decision(source="", handoff=ERROR, note=f"{type(exc).__name__}: {exc}"[:200])
        if not decision.latency_s:
            decision.latency_s = time.monotonic() - start
        return decision

    def ask(self, robot: str, gate, snapshot: dict) -> Future:
        self.dispatch.open(robot, gate)
        if self._sync:
            done: Future = Future()
            done.set_result(self._decide(snapshot))
            return done
        return self._pool.submit(self._decide, snapshot)

    def finish(self, robot: str, gate) -> None:
        self.dispatch.close(robot, gate)

    def usage(self) -> dict:
        ledger = getattr(self._advisor, "ledger", None)
        return ledger.to_dict() if ledger is not None and hasattr(ledger, "to_dict") else {}

    def close(self) -> None:
        self._closed = True
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._eyes.shutdown(wait=False, cancel_futures=True)
        self._close_advisor()

    def _close_advisor(self) -> None:
        if self._advisor is not None and hasattr(self._advisor, "close"):
            try:
                self._advisor.close()
            except Exception as exc:
                _log.warning("agent recovery advisor close failed: %s", exc)
