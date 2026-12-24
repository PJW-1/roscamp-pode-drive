# ---- 로봇(핑키)에서 도는 복구 에이전트: 관제 쪽 창구(RemoteDesk)와 로봇 쪽 일꾼(RobotAgent) ----
# 로봇의 에이전트는 고르기만 한다. 도구 호출은 글로 관제에 오고, 관제가 PC에서 돌 때와 같은 검사(Dispatch)를 한 뒤
# 받아들인 행동만 관제가 실행한다. 로봇이 "받아들여졌다"고 말해도 믿지 않고 관제가 받아들인 것만 쓴다.
# 끊김 · 늦음 · 틀린 글은 모두 넘김(룰 복구)으로 끝난다. 글을 나르는 것(ROS)은 부르는 쪽 몫이다.
#
# 글(JSON, v=1). 내려감(관제 → 로봇): ask{id, timeout_s, snapshot} · tool_result{id, n, status, detail}
#               올라옴(로봇 → 관제): hello{ready, source, note} · tool{id, n, tool, args} · decision{id, 값들}
from __future__ import annotations

import json
import logging
import math
import queue
import threading
import time
import uuid
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor

from . import contract as c

_log = logging.getLogger(__name__)
V = 1
HELLO_S = 1.0  # 로봇이 살아 있음을 알리는 주기
ALIVE_S = 3.0  # 이만큼 조용하면 묻지 않고 바로 룰 복구로 넘긴다
NOTE_WAIT_S = 0.5  # 행동을 받아들인 뒤 까닭 · 사용량 글을 이만큼만 더 기다린다
ROBOT_MARGIN_S = 0.3  # 로봇은 관제의 시한보다 이만큼 먼저 끝낸다(글이 오가는 시간)
_NOTE_MAX = 200
_NUMBERS = ("distance_m", "x", "y", "seconds")


def dumps(kind: str, **body) -> str:
    return json.dumps({"v": V, "type": kind, **body}, ensure_ascii=False, default=str)


def loads(text: str) -> dict:
    """약속에 맞는 글이면 사전, 아니면 빈 사전."""
    try:
        msg = json.loads(text)
    except (TypeError, ValueError):
        return {}
    ok = isinstance(msg, dict) and msg.get("v") == V and isinstance(msg.get("type"), str)
    return msg if ok else {}


def call_tool(gateway, robot: str, tool: str, args) -> c.ActionResult:
    """글로 온 도구 호출 하나. 이름 · 인자가 약속과 다르면 관제 검사에 닿지 않는다."""
    names = c.TOOL_ARGS.get(tool)
    if names is None or not isinstance(args, dict) or set(args) != set(names):
        return c.ActionResult(c.REJECTED, "not a known tool call")
    for name in names:
        value = args[name]
        good = (type(value) in (int, float) and math.isfinite(value)) if name in _NUMBERS else isinstance(value, str)
        if not good:
            return c.ActionResult(c.REJECTED, f"bad value for {name}")
    return getattr(gateway, tool)(robot, *(args[name] for name in names))


# ---- 관제 쪽 ----
class _Usage:
    """로봇이 알린 호출 · 토큰 · 비용 누계(기록용. 비용의 상한은 모델 중계가 지킨다)."""

    def __init__(self):
        self._lock = threading.Lock()
        self._sum = {"calls": 0, "input_tokens": 0, "output_tokens": 0, "cost_usd": 0.0}

    def add(self, d: c.Decision) -> None:
        with self._lock:
            for key in self._sum:
                self._sum[key] = round(self._sum[key] + getattr(d, key), 6)

    def to_dict(self) -> dict:
        with self._lock:
            return dict(self._sum)


class RemoteDesk:
    """막힌 로봇 하나의 상태를 그 로봇의 에이전트에 묻는다. decide는 한 번에 하나만 돈다(Runner의 일꾼 하나)."""

    def __init__(self, gateway: c.Gateway, timeout_s: float = 12.0,
                 send: Callable[[str, str], None] | None = None, alive_s: float = ALIVE_S):
        self.gateway, self.timeout_s, self.alive_s = gateway, timeout_s, alive_s
        self.send = send  # (로봇, 글) -> 없음. 관제 노드가 토픽에 잇는다
        self.ledger = _Usage()
        self._lock = threading.Lock()
        self._hello: dict[str, tuple[float, dict]] = {}  # 로봇 -> (받은 때, 마지막 hello)
        self._open: tuple[str, str, queue.Queue] | None = None  # 열린 물음(로봇, id, 글)

    def alive(self, robot: str) -> bool:
        with self._lock:
            at, hello = self._hello.get(robot, (-math.inf, {}))
        return hello.get("ready") is True and time.monotonic() - at <= self.alive_s

    def deliver(self, robot: str, text: str) -> None:
        """로봇에서 온 글 하나(아무 스레드). 열린 물음의 그 로봇이 보낸 것만 넘긴다."""
        msg = loads(text)
        if not msg:
            return
        with self._lock:
            if msg["type"] == "hello":
                self._hello[robot] = (time.monotonic(), msg)
            elif self._open is not None and self._open[:2] == (robot, msg.get("id")):
                self._open[2].put(msg)

    def decide(self, snapshot: dict) -> c.Decision:
        robot, t0 = str(snapshot["robot"]), time.monotonic()
        if self.send is None or not self.alive(robot):
            with self._lock:
                why = str(self._hello.get(robot, (0, {}))[1].get("note") or "")
            return c.Decision("", handoff=c.ERROR, note=f"no agent on {robot} {why}".strip()[:_NOTE_MAX])
        ask_id, inbox = uuid.uuid4().hex, queue.Queue()
        with self._lock:
            self._open = (robot, ask_id, inbox)
        try:
            self.send(robot, dumps("ask", id=ask_id, timeout_s=self.timeout_s, snapshot=snapshot))
            decision = self._listen(robot, ask_id, inbox, t0 + self.timeout_s)
        except Exception as exc:  # 보내기 실패: 룰 복구가 맡는다
            decision = c.Decision("", handoff=c.ERROR, note=f"{type(exc).__name__}: {exc}"[:_NOTE_MAX])
        finally:
            with self._lock:
                self._open = None
        decision.latency_s = time.monotonic() - t0
        self.ledger.add(decision)
        return decision

    def _listen(self, robot: str, ask_id: str, inbox: queue.Queue, deadline: float) -> c.Decision:
        action = result = None
        seen: set = set()
        while (left := deadline - time.monotonic()) > 0:
            try:
                msg = inbox.get(timeout=left)
            except queue.Empty:
                break
            if msg["type"] == "decision":
                return _merge(msg, action, result)
            if msg["type"] != "tool" or msg.get("n") in seen:
                continue
            seen.add(msg.get("n"))
            if len(seen) > c.MAX_TOOL_CALLS:
                got = c.ActionResult(c.REJECTED, "tool limit for this decision reached")
            else:
                got = call_tool(self.gateway, robot, msg.get("tool"), msg.get("args"))
            if got.ok and action is None:
                action = c.Action(msg["tool"], dict(msg["args"]))
                deadline = min(deadline, time.monotonic() + NOTE_WAIT_S)
            result = got
            self.send(robot, dumps("tool_result", id=ask_id, n=msg.get("n"), status=got.status, detail=got.detail))
        if action is not None:  # 까닭 글이 안 왔을 뿐, 관제는 이미 받아들였다
            return self._unheard(robot, action, result)
        return c.Decision(self._source(robot), handoff=c.TIMEOUT, note=f"no answer from the agent on {robot}")

    def _unheard(self, robot: str, action: c.Action, result: c.ActionResult) -> c.Decision:
        return c.Decision(self._source(robot), action, result, note="the agent's reason did not arrive")

    def _source(self, robot: str) -> str:
        with self._lock:
            return _source(self._hello.get(robot, (0, {}))[1])

    def close(self) -> None:
        self.send = None


def _source(msg: dict) -> str:
    return c.FROM_LLM if msg.get("source") == c.FROM_LLM else c.FROM_FAKE


def _count(msg: dict, key: str) -> float:
    value = msg.get(key)
    return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else 0


def _merge(msg: dict, action: c.Action | None, result: c.ActionResult | None) -> c.Decision:
    """로봇의 끝 글에서는 까닭과 사용량만 받는다. 행동은 관제가 받아들인 것, 넘김은 행동이 없을 때만."""
    handoff = "" if action else (msg.get("handoff") if msg.get("handoff") in c.HANDOFFS else c.NO_ACTION)
    return c.Decision(_source(msg), action, result, handoff, int(_count(msg, "calls")),
                      int(_count(msg, "input_tokens")), int(_count(msg, "output_tokens")),
                      float(_count(msg, "cost_usd")), note=str(msg.get("note") or "")[:_NOTE_MAX])


class Routed:
    """이름을 적은 로봇은 자기 에이전트에, 나머지는 관제 PC의 에이전트에 묻는다(PC 것은 처음 쓸 때 띄운다)."""

    def __init__(self, robots, desk: RemoteDesk, make_local: Callable[[], object]):
        self.robots, self.desk, self._make_local, self._local = tuple(robots), desk, make_local, None

    def warm_local(self):
        if self._local is None:
            self._local = self._make_local()
        return self._local

    def decide(self, snapshot: dict) -> c.Decision:
        asked = self.desk if snapshot["robot"] in self.robots else self.warm_local()
        return asked.decide(snapshot)

    @property
    def ledger(self):
        return self

    def to_dict(self) -> dict:
        total = self.desk.ledger.to_dict()
        local = getattr(self._local, "ledger", None)
        for key, value in (local.to_dict() if local is not None else {}).items():
            total[key] = round(total[key] + value, 6) if key in total else value
        return total

    def close(self) -> None:
        self.desk.close()
        if self._local is not None:
            self._local.close()


# ---- 로봇 쪽 ----
class _FarGateway:
    """로봇의 Advisor가 부르는 관제 창구. 부를 때마다 관제에 묻고 답을 기다린다."""

    def __init__(self, agent: RobotAgent):
        self._agent = agent

    def __getattr__(self, tool: str):
        if tool not in c.TOOL_ARGS:
            raise AttributeError(tool)
        names = c.TOOL_ARGS[tool]

        def ask(robot: str, *args) -> c.ActionResult:
            return self._agent.call_fleet(robot, tool, dict(zip(names, args, strict=True)))
        return ask


class RobotAgent:
    """물음이 오면 Advisor 하나로 판단하고 도구 호출을 관제에 보낸다. 움직임 명령은 내지 않는다."""

    def __init__(self, robot: str, advisor_factory, send: Callable[[str], None]):
        self.robot, self._factory, self._send = robot, advisor_factory, send
        self._advisor, self._broken = None, "starting"
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="agent")
        self._cond = threading.Condition()
        self._ask: dict = {}  # 지금 물음: id, deadline, n, results
        self._thinking = None  # 일꾼이 판단하고 있는 물음의 id(새 물음이 와도 앞 판단이 아직 돌 수 있다)
        self._closed = False

    def warm(self) -> None:
        """꾸러미를 읽는 데 몇 초가 들어 뒤에서 미리 띄운다. 끝날 때까지 hello는 ready가 아니다."""
        self._pool.submit(self._start)

    def _start(self) -> None:
        try:
            self._advisor, self._broken = self._factory(_FarGateway(self)), ""
        except Exception as exc:
            self._broken = f"{type(exc).__name__}: {exc}"[:_NOTE_MAX]
            _log.warning("the recovery agent could not start: %s", self._broken)

    def hello(self) -> None:
        """HELLO_S마다 부른다."""
        self._send(dumps("hello", ready=self._advisor is not None, note=self._broken,
                         source=getattr(self._advisor, "source", "")))

    def on_message(self, text: str) -> None:
        """관제에서 온 글 하나(아무 스레드)."""
        msg = loads(text)
        kind, ask_id = msg.get("type"), msg.get("id")
        if kind == "ask" and self._advisor is not None and isinstance(msg.get("snapshot"), dict):
            limit = _count(msg, "timeout_s") - ROBOT_MARGIN_S
            if msg["snapshot"].get("robot") != self.robot or limit <= 0 or self._closed:
                return
            with self._cond:  # 새 물음은 앞 물음을 닫는다: 앞 판단의 도구 호출은 이제 관제에 가지 않는다
                self._ask = {"id": ask_id, "deadline": time.monotonic() + limit, "n": 0, "results": {}}
                self._cond.notify_all()
            self._pool.submit(self._think, ask_id, msg["snapshot"])
        elif kind == "tool_result":
            with self._cond:
                if ask_id == self._ask.get("id"):
                    self._ask["results"][msg.get("n")] = msg
                    self._cond.notify_all()

    def call_fleet(self, robot: str, tool: str, args: dict) -> c.ActionResult:
        with self._cond:
            ask = self._ask
            if not ask or ask["id"] != self._thinking or robot != self.robot:
                return c.ActionResult(c.REJECTED, "no open decision")
            ask["n"] += 1
            n = ask["n"]
        self._send(dumps("tool", id=ask["id"], n=n, tool=tool, args=args))
        with self._cond:
            self._cond.wait_for(lambda: n in ask["results"] or self._ask is not ask,
                                timeout=max(0.0, ask["deadline"] - time.monotonic()))
            got = ask["results"].get(n)
        if got is None:
            raise TimeoutError("the fleet did not answer")
        status = got.get("status")
        return c.ActionResult(status if status in c.RESULTS else c.REJECTED, str(got.get("detail") or ""))

    def _think(self, ask_id: str, snapshot: dict) -> None:
        with self._cond:
            if self._ask.get("id") != ask_id:
                return
            self._thinking = ask_id
            left = self._ask["deadline"] - time.monotonic()
        try:
            d = self._advisor.decide(snapshot, timeout_s=max(0.0, left))
        except Exception as exc:
            d = c.Decision("", handoff=c.ERROR, note=f"{type(exc).__name__}: {exc}"[:_NOTE_MAX])
        with self._cond:
            if self._ask.get("id") == ask_id:
                self._ask = {}
        self._send(dumps("decision", id=ask_id, source=d.source, handoff=d.handoff, calls=d.calls,
                         input_tokens=d.input_tokens, output_tokens=d.output_tokens, cost_usd=d.cost_usd,
                         note=d.note))

    def close(self) -> None:
        self._closed = True
        with self._cond:
            self._ask = {}
            self._cond.notify_all()
        self._pool.shutdown(wait=False, cancel_futures=True)
        if self._advisor is not None:
            self._advisor.close()
