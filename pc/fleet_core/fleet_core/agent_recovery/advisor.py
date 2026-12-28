# ---- 에이전트 복구의 LLM 판단(Strands Agents + MCP 도구 일곱) ----
# decide()는 관제의 일꾼 스레드에서 불린다. 한 번의 판단 = 상태 하나를 보내 도구 하나가 관제에 받아들여질 때까지.
# - 시한(timeout_s)은 decide 시작부터 벽시계로 잰다. 넘으면 TIMEOUT으로 넘기고, 그 뒤 늦게 온 도구 호출은 Gateway에 닿지 않는다
#   (판단마다 "허가"를 두고, 허가는 이 판단의 에이전트가 도구를 부르기 직전에만 생긴다. 판단을 닫으면 허가도 사라진다)
# - 도구가 받아들여지면 그 자리에서 끝낸다(모델을 한 번 더 부르지 않는다). 거절 · 쓸 수 없음이면 한 번 더 고를 수 있다
# - 판의 모델 요청 수 상한(call_cap)에 닿으면 부르지 않고 BUDGET으로 넘긴다
# - 키가 없으면 FakeModel(네트워크 없음, 상태만 보고 정해진 순서로 고름)
from __future__ import annotations

import asyncio
import json
import os
import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from dataclasses import field as dc_field
from pathlib import Path
from typing import Any

from mcp.client._memory import InMemoryTransport
from strands import Agent
from strands.hooks import AfterToolsEvent, BeforeModelCallEvent, BeforeToolCallEvent
from strands.models import Model
from strands.tools.executors import SequentialToolExecutor
from strands.tools.mcp import MCPClient

from . import contract as c
from . import prompts
from .mcp_tools import build_server

# ---- 값($ / 백만 토큰: 입력, 출력). 모델 id에 날짜를 붙이지 않는다 ----
PRICES = {
    "claude-opus-5-6": (4.0, 20.0),
    "claude-opus-5-5": (4.0, 20.0),
    "claude-sonnet-5-5": (2.0, 10.0),
    "claude-haiku-5-5": (0.10, 0.50),
}

_NOTE_MAX = 200
_END_TEXT = "[fleet] decision closed"  # 관제가 끝낸 차례의 글(까닭에서 뺀다)


def cost_usd(model_id: str, input_tokens: int, output_tokens: int) -> float:
    """토큰 수로 값을 낸다. 표에 없는 모델은 0."""
    price_in, price_out = PRICES.get(model_id, (0.0, 0.0))
    return (input_tokens * price_in + output_tokens * price_out) / 1_000_000


def load_env(repo_root: str | Path) -> bool:
    """<repo_root>/.env를 읽되 이미 있는 환경 변수는 덮지 않는다. 키가 있는지만 돌려준다(키 값은 찍지 않는다)."""
    from dotenv import load_dotenv

    path = Path(repo_root) / ".env"
    if path.is_file():
        load_dotenv(path, override=False)
    return bool(os.environ.get("ANTHROPIC_API_KEY", "").strip())


def _norm(value: Any) -> Any:
    """허가 열쇠용 값 맞추기: 수(또는 수 글자)는 소수 넷째 자리, 나머지는 글자."""
    if isinstance(value, bool):
        return str(value)
    try:
        return round(float(value), 4)
    except (TypeError, ValueError):
        return str(value)


def action_key(tool: str, args: dict | None) -> str:
    """도구와 인자를 비교용 글 하나로(모르는 인자는 뺀다)."""
    args = args or {}
    names = c.TOOL_ARGS.get(tool, tuple(sorted(args)))
    return json.dumps([tool, {n: _norm(args.get(n)) for n in (*names, *c.extra_args(tool, args))}], sort_keys=True)


@dataclass
class AdvisorConfig:
    model_id: str = "claude-opus-5-6"
    effort: str = "low"  # output_config.effort. 빈 글이면 보내지 않는다
    timeout_s: float = 12.0  # decide 시작부터의 벽시계 시한
    more_s: float = 0.0  # 거절되어 다시 고를 때마다 그 시한에 더하는 시간(agent_more_s)
    call_cap: int = 20  # 판(Advisor 하나)의 모델 요청 수 상한
    max_tool_calls: int = c.MAX_TOOL_CALLS  # 판단 하나에서 부를 수 있는 도구 수(거절되면 다시)
    # 1024에서는 두 로봇을 함께 움직이는 물음의 첫 답이 다섯 번에 두 번 잘렸다(12-26, claude-opus-5-6). 초당 100토큰쯤이라 시한이 25 s면 2048도 넘을 수 있다
    max_tokens: int = 4096
    fake: bool | None = None  # None = 키가 없을 때 가짜
    fake_delay_s: float = 0.0  # 가짜 모델의 인공 지연(시한 시험용)
    pair: bool = False  # make_way가 두 로봇의 단계도 받는다(agent_pair)
    facts: bool = False  # 지금 상황을 읽는 법과 관제 검사의 규칙을 지시문에 더하고, 후보를 계산만 해 보는 도구를 더한다(agent_facts)
    base_url: str = ""  # 모델 요청을 보낼 곳(relay.py). 빈 글이면 SDK 기본. 로봇에는 진짜 키를 두지 않는다


class Ledger:
    """판 하나의 호출 · 토큰 · 비용 누계(스레드 안전)."""

    def __init__(self, call_cap: int, model_id: str):
        self._lock = threading.Lock()
        self.call_cap = call_cap
        self.model_id = model_id
        self.calls = 0  # 모델 요청 수(가짜 포함)
        self.fake_calls = 0
        self.decisions: dict[str, int] = {}  # 출처별 판단 수
        self.handoffs: dict[str, int] = {}  # 넘김 사유별 수
        self.input_tokens = 0
        self.output_tokens = 0
        self.cost_usd = 0.0

    def calls_left(self) -> int:
        with self._lock:
            return max(0, self.call_cap - self.calls)

    def take_call(self, fake: bool) -> bool:
        """요청 하나를 상한 안에서 잡는다. 상한이면 False."""
        with self._lock:
            if self.calls >= self.call_cap:
                return False
            self.calls += 1
            self.fake_calls += int(fake)
            return True

    def add_usage(self, input_tokens: int, output_tokens: int) -> float:
        cost = cost_usd(self.model_id, input_tokens, output_tokens)
        with self._lock:
            self.input_tokens += input_tokens
            self.output_tokens += output_tokens
            self.cost_usd += cost
        return cost

    def record(self, decision: c.Decision) -> None:
        with self._lock:
            self.decisions[decision.source] = self.decisions.get(decision.source, 0) + 1
            if decision.handoff:
                self.handoffs[decision.handoff] = self.handoffs.get(decision.handoff, 0) + 1

    def to_dict(self) -> dict:
        with self._lock:
            return {
                "model_id": self.model_id,
                "call_cap": self.call_cap,
                "calls": self.calls,
                "fake_calls": self.fake_calls,
                "decisions": dict(self.decisions),
                "handoffs": dict(self.handoffs),
                "input_tokens": self.input_tokens,
                "output_tokens": self.output_tokens,
                "cost_usd": round(self.cost_usd, 6),
                "timeouts": self.handoffs.get(c.TIMEOUT, 0),
                "errors": self.handoffs.get(c.ERROR, 0),
                "budget_stops": self.handoffs.get(c.BUDGET, 0),
            }


# ---- 가짜 모델 ----
def fake_choice(snapshot: dict, used: set[str]) -> tuple[str, dict, str] | None:
    """상태만 보고 정해진 순서로 아직 안 해 본 도구 하나를 고른다(없으면 None)."""
    tried = {action_key(t.get("tool", ""), t.get("args")) for t in snapshot.get("tried") or []}
    skip = tried | used
    options: list[tuple[str, dict, str]] = []
    people = [p for p in snapshot.get("people") or [] if p.get("valid") and p.get("kind") == "person"
              and (p.get("in_way_now") or p.get("in_way_2s"))]
    if any(p.get("moving") and not p.get("in_way_2s") for p in people):
        options.append((c.WAIT, {"seconds": 3.0}, "a person is passing"))
    if any(not p.get("moving") and p.get("in_way_now") for p in people):
        options.append((c.DETOUR, {}, "a person stands in the way"))
    robots = [b for b in snapshot.get("blockers") or [] if b.get("kind") == "robot" and b.get("robot")]
    for b in sorted(robots, key=lambda b: b.get("dist_m") if b.get("dist_m") is not None else 1e9):
        options.append((c.MAKE_WAY, {"other_robot": b["robot"], "to": c.PARKING}, f"robot {b['robot']} blocks the way"))
    exit_ = snapshot.get("keepout_exit")
    if snapshot.get("in_keepout") and exit_:
        options.append((c.MOVE_TO, {"x": exit_["x"], "y": exit_["y"]}, "inside a keepout zone"))
    if snapshot.get("pose_doubt"):
        options.append((c.RELOCALIZE, {}, "pose looks wrong"))
    for m in snapshot.get("moves") or []:
        if m.get("can_turn_after") and not (snapshot.get("turn_in_place") or {}).get("now"):
            options.append((c.DRIVE, {"steps": m["steps"]}, "this gives room to turn"))
    back = (snapshot.get("clearance_m") or {}).get("back")
    if back is not None and back >= 0.10:
        options.append((c.BACK_UP, {"distance_m": 0.06}, "free space behind"))
    for p in snapshot.get("free_points") or []:
        options.append((c.MOVE_TO, {"x": p["x"], "y": p["y"]}, "free point nearby"))
    options.append((c.WAIT, {"seconds": 5.0}, "wait for the way to clear"))
    for tool, args, reason in options:
        if action_key(tool, args) not in skip:
            return tool, args, reason
    return None


def _read_conversation(messages: list) -> tuple[dict, set[str]]:
    """대화에서 상태 사전과 이 판단에서 이미 부른 도구를 꺼낸다."""
    snapshot: dict = {}
    used: set[str] = set()
    for msg in messages:
        for block in msg.get("content") or []:
            if msg.get("role") == "user" and "text" in block and not snapshot:
                snapshot = prompts.parse_snapshot(block["text"]) or {}
            if msg.get("role") == "assistant" and "toolUse" in block:
                used.add(action_key(block["toolUse"].get("name", ""), block["toolUse"].get("input")))
    return snapshot, used


class FakeModel(Model):
    """키가 없을 때 쓰는 결정적 가짜 모델(네트워크 없음, 토큰 0)."""

    def __init__(self, delay_s: float = 0.0):
        self.config: dict[str, Any] = {"model_id": "fake", "delay_s": delay_s}

    def update_config(self, **model_config: Any) -> None:
        self.config.update(model_config)

    def get_config(self) -> dict[str, Any]:
        return dict(self.config)

    async def structured_output(self, output_model, prompt, system_prompt=None, **kwargs):
        raise NotImplementedError("FakeModel has no structured output")
        yield  # 비동기 생성기로 만든다

    async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
        if self.config.get("delay_s"):
            await asyncio.sleep(float(self.config["delay_s"]))
        snapshot, used = _read_conversation(messages)
        names = {spec["name"] for spec in tool_specs or []}
        choice = fake_choice(snapshot, used)
        if choice is not None and choice[0] not in names:
            choice = None
        yield {"messageStart": {"role": "assistant"}}
        reason = choice[2] if choice else "nothing left to try; handing over to rule recovery"
        yield {"contentBlockStart": {"start": {}}}
        yield {"contentBlockDelta": {"delta": {"text": reason}}}
        yield {"contentBlockStop": {}}
        if choice:
            tool, args, _ = choice
            tool_use_id = f"fake-{uuid.uuid4().hex[:8]}"
            yield {"contentBlockStart": {"start": {"toolUse": {"name": tool, "toolUseId": tool_use_id}}}}
            yield {"contentBlockDelta": {"delta": {"toolUse": {"input": json.dumps(args)}}}}
            yield {"contentBlockStop": {}}
        yield {"messageStop": {"stopReason": "tool_use" if choice else "end_turn"}}
        yield {
            "metadata": {
                "usage": {"inputTokens": 0, "outputTokens": 0, "totalTokens": 0},
                "metrics": {"latencyMs": 0},
            }
        }


def make_anthropic_model(config: AdvisorConfig, api_key: str) -> Model:
    """진짜 모델. temperature/top_p/top_k · thinking · 강제 tool_choice는 보내지 않는다(API가 거절)."""
    from strands.models.anthropic import AnthropicModel

    kwargs: dict[str, Any] = {"model_id": config.model_id, "max_tokens": config.max_tokens}
    if config.effort:
        kwargs["params"] = {"output_config": {"effort": config.effort}}
    # 시한이 짧으니 SDK 재시도는 끄고 요청 시한을 판단 시한에 맞춘다
    # 연결은 요청마다 닫는다: strands는 판단마다 이벤트 루프를 새로 열고 닫아서, 살려 둔 연결은 닫힌 루프에 묶여 다음 요청이 바로 실패한다
    return AnthropicModel(
        client_args={"api_key": api_key, "timeout": config.timeout_s + config.more_s * (config.max_tool_calls - 1), "max_retries": 0,
                     "default_headers": {"Connection": "close"},
                     **({"base_url": config.base_url} if config.base_url else {})}, **kwargs
    )


# ---- 판단 하나의 상태(잠금 안에서만 고친다) ----
@dataclass
class _Slot:
    robot: str
    deadline: float  # 이 시각(monotonic)까지 받아들일 답을 기다린다. 다시 고를 때마다 늘어난다
    open: bool = True
    permits: list[str] = dc_field(default_factory=list)
    tool_calls: int = 0
    tests: int = 0  # 후보를 계산만 해 본 수(고른 것이 아니다)
    seen: int = 0  # 시한을 마지막으로 늘려 줄 때까지 부른 도구 · 계산의 수
    more: int = 0  # 시한을 늘려 준 수
    action: c.Action | None = None
    result: c.ActionResult | None = None
    last_result: c.ActionResult | None = None
    gateway_error: str = ""
    calls: int = 0
    input_tokens: int = 0
    output_tokens: int = 0
    cost_usd: float = 0.0
    budget_stop: bool = False


class _GuardedGateway:
    """MCP 손잡이와 진짜 Gateway 사이. 열린 판단 · 그 로봇 · 허가가 있을 때만 넘긴다."""

    def __init__(self, advisor: Advisor):
        self._adv = advisor

    def _act(self, robot: str, tool: str, args: dict, fn: Callable[[], c.ActionResult]) -> c.ActionResult:
        adv = self._adv
        with adv._lock:  # 판단을 닫는 쪽도 이 잠금을 잡으므로 닫힌 뒤에는 Gateway에 닿지 않는다
            slot = adv._slot
            if slot is None or not slot.open or robot != slot.robot:
                return c.ActionResult(c.REJECTED, "no open decision")
            key = action_key(tool, args)
            if key not in slot.permits:
                return c.ActionResult(c.REJECTED, "not requested in this decision")
            slot.permits.remove(key)
            try:
                result = fn()
            except Exception as exc:
                slot.gateway_error = f"{type(exc).__name__}: {exc}"[:_NOTE_MAX]
                raise
            slot.last_result = result
            if result.ok and slot.action is None:
                slot.action, slot.result = c.Action(tool, dict(args)), result
            return result

    def back_up(self, robot: str, distance_m: float) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.BACK_UP, {"distance_m": distance_m}, lambda: gw.back_up(robot, distance_m))

    def move_to(self, robot: str, x: float, y: float) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.MOVE_TO, {"x": x, "y": y}, lambda: gw.move_to(robot, x, y))

    def drive(self, robot: str, steps: str) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.DRIVE, {"steps": steps}, lambda: gw.drive(robot, steps))

    def wait(self, robot: str, seconds: float) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.WAIT, {"seconds": seconds}, lambda: gw.wait(robot, seconds))

    def make_way(self, robot: str, other: str, to: str, *steps: str) -> c.ActionResult:
        gw, args = self._adv.gateway, {"other_robot": other, "to": to, **dict(zip(c.OPTIONAL_ARGS[c.MAKE_WAY], steps, strict=False))}
        args = {n: args[n] for n in (*c.TOOL_ARGS[c.MAKE_WAY], *c.extra_args(c.MAKE_WAY, args))}
        return self._act(robot, c.MAKE_WAY, args, lambda: gw.make_way(robot, other, to, *steps))

    def relocalize(self, robot: str) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.RELOCALIZE, {}, lambda: gw.relocalize(robot))

    def rl_escape(self, robot: str) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.RL_ESCAPE, {}, lambda: gw.rl_escape(robot))

    def test_moves(self, robot: str, candidates: list) -> str:
        """후보를 계산만 해 본다: 고르는 것이 아니라 허가 · 결과를 남기지 않는다."""
        adv = self._adv
        with adv._lock:
            slot = adv._slot
            if slot is None or not slot.open or robot != slot.robot:
                return "no open decision"
        return adv.gateway.test_moves(robot, candidates)

    def detour(self, robot: str) -> c.ActionResult:
        gw = self._adv.gateway
        return self._act(robot, c.DETOUR, {}, lambda: gw.detour(robot))


def _talk(agent: Agent) -> list:
    """모델이 한 말 · 부른 도구 · 들은 답의 차례. 보낸 상태는 관제가 따로 적으므로 뺀다. 시한을 넘긴 판단은 그때까지의 것만 있다."""
    out = []
    for msg in list(agent.messages)[1:]:
        for block in msg.get("content") or []:
            if "text" in block:
                out.append({"by": msg.get("role"), "text": block["text"]})
            elif "toolUse" in block:
                out.append({"by": "assistant", "tool": block["toolUse"].get("name"), "args": block["toolUse"].get("input")})
            elif "toolResult" in block:
                got = block["toolResult"]
                out.append({"by": "tool", "status": got.get("status"),
                            "text": " ".join(str(c.get("text", c.get("json", ""))) for c in got.get("content") or [])})
    return out


class Advisor:
    """막힌 로봇 상태 하나에 복구 도구 하나를 고르고 관제에 실행을 맡긴다."""

    def __init__(
        self,
        config: AdvisorConfig,
        gateway: c.Gateway,
        repo_root: str | Path | None = None,
        *,
        model: Model | None = None,  # 시험용 덮어쓰기
    ):
        self.config = config
        self.gateway = gateway
        has_key = load_env(repo_root) if repo_root is not None else bool(os.environ.get("ANTHROPIC_API_KEY", "").strip())
        self.fake = config.fake if config.fake is not None else not has_key
        if model is not None:
            self._model = model
        elif self.fake:
            self._model = FakeModel(delay_s=config.fake_delay_s)
        else:
            self._model = make_anthropic_model(config, os.environ["ANTHROPIC_API_KEY"].strip())
        self.source = c.FROM_FAKE if self.fake else c.FROM_LLM
        self.ledger = Ledger(config.call_cap, "fake" if self.fake else config.model_id)
        self._lock = threading.Lock()
        self._decide_lock = threading.Lock()
        self._slot: _Slot | None = None
        self._server = build_server(_GuardedGateway(self), self._current_robot, config.pair, config.facts)
        # MCP 연결은 Advisor가 사는 동안 하나만 연다(여는 값이 공짜가 아니다)
        self._client = MCPClient(lambda: InMemoryTransport(self._server), startup_timeout=10)
        self._client.start()
        self._tools = list(self._client.list_tools_sync())
        self._closed = False

    @property
    def tool_names(self) -> list[str]:
        return [t.tool_name for t in self._tools]

    def _current_robot(self) -> str:
        with self._lock:
            return self._slot.robot if self._slot is not None else ""

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._client.stop(None, None, None)

    # ---- 에이전트 하나(판단마다 새로) ----
    def _make_agent(self, slot: _Slot) -> Agent:
        cfg = self.config

        def is_live() -> bool:  # 잠금 안에서 부른다
            return self._slot is slot and slot.open

        def on_event(**kwargs: Any) -> None:
            chunk = kwargs.get("event")
            if isinstance(chunk, dict) and "metadata" in chunk:
                usage = chunk["metadata"].get("usage") or {}
                tin, tout = int(usage.get("inputTokens") or 0), int(usage.get("outputTokens") or 0)
                cost = self.ledger.add_usage(tin, tout)
                with self._lock:
                    slot.input_tokens += tin
                    slot.output_tokens += tout
                    slot.cost_usd += cost

        def before_model(event: BeforeModelCallEvent) -> None:
            with self._lock:
                stop = not is_live() or slot.action is not None
            if stop:
                event.cancel = True
                return
            if not self.ledger.take_call(self.fake):
                with self._lock:
                    slot.budget_stop = True
                event.cancel = True
                return
            with self._lock:
                slot.calls += 1

        def before_tool(event: BeforeToolCallEvent) -> None:
            name = event.tool_use.get("name", "")
            with self._lock:
                if not is_live():
                    event.cancel_tool = "decision closed"
                elif name == c.TEST_MOVES and slot.action is None:
                    if slot.tests >= c.TESTS_MAX:
                        event.cancel_tool = f"at most {c.TESTS_MAX} tests for one question: choose a tool now"
                    slot.tests += 1
                elif slot.action is not None or slot.tool_calls >= cfg.max_tool_calls:
                    event.cancel_tool = "tool limit for this decision reached"
                else:
                    slot.tool_calls += 1
                    slot.permits.append(action_key(name, event.tool_use.get("input")))

        def after_tools(event: AfterToolsEvent) -> None:
            with self._lock:
                done = not is_live() or slot.action is not None or slot.tool_calls >= cfg.max_tool_calls
                # 고른 것이 거절됐거나 후보를 계산해 보아 모델이 다시 답한다. 늘려 주는 수는 전과 같아 판단 하나의 가장 긴 시간도 전과 같다
                if not done and slot.tool_calls + slot.tests > slot.seen and slot.more < cfg.max_tool_calls - 1:
                    slot.deadline += cfg.more_s
                    slot.seen, slot.more = slot.tool_calls + slot.tests, slot.more + 1
            if done:
                event.end_turn = _END_TEXT

        agent = Agent(
            model=self._model,
            tools=list(self._tools),
            system_prompt=prompts.system_prompt(cfg.pair, cfg.facts),
            callback_handler=on_event,
            tool_executor=SequentialToolExecutor(),
        )
        agent.add_hook(before_model, BeforeModelCallEvent)
        agent.add_hook(before_tool, BeforeToolCallEvent)
        agent.add_hook(after_tools, AfterToolsEvent)
        return agent

    @staticmethod
    def _reason(agent: Agent) -> str:
        for msg in reversed(agent.messages):
            if msg.get("role") != "assistant":
                continue
            texts = [b["text"].strip() for b in msg.get("content") or [] if b.get("text") and b["text"] != _END_TEXT]
            if any(texts):
                return " ".join(t for t in texts if t)[:_NOTE_MAX]
        return ""

    def decide(self, snapshot: dict, timeout_s: float | None = None) -> c.Decision:
        """판단 하나(timeout_s를 주면 이번만 그 시한. 거절되어 다시 고를 때마다 more_s가 더해진다). 한 번에 한 판단만 돈다(도구가 막힌 로봇을 current_robot 하나로 알기 때문). 앞 판단이
        시한 안에 안 끝나면 기다린 만큼 시한을 쓰고, 다 쓰면 TIMEOUT."""
        t0 = time.monotonic()
        limit = self.config.timeout_s if timeout_s is None else timeout_s
        deadline = t0 + limit
        if self.ledger.calls_left() <= 0:
            decision = c.Decision(source=self.source, handoff=c.BUDGET, note="call cap reached")
            self.ledger.record(decision)
            return decision
        if not self._decide_lock.acquire(timeout=limit):
            decision = c.Decision(
                source=self.source, handoff=c.TIMEOUT, note="advisor busy", latency_s=time.monotonic() - t0
            )
            self.ledger.record(decision)
            return decision
        try:
            return self._decide(snapshot, t0, deadline)
        finally:
            self._decide_lock.release()

    def _decide(self, snapshot: dict, t0: float, deadline: float) -> c.Decision:
        slot = _Slot(robot=str(snapshot["robot"]), deadline=deadline)
        with self._lock:
            self._slot = slot
        box: dict[str, Any] = {}
        cancel = threading.Event()
        try:
            agent = self._make_agent(slot)
            content = prompts.render_content(snapshot)
        except Exception as exc:
            box["error"] = exc
            agent = None

        def run() -> None:
            try:
                box["result"] = agent(content, cancel_signal=cancel)
            except Exception as exc:
                box["error"] = exc

        worker = None
        if agent is not None:
            worker = threading.Thread(target=run, name=f"advisor-{slot.robot}", daemon=True)
            worker.start()
            while worker.is_alive() and (left := slot.deadline - time.monotonic()) > 0.0:  # 기다리는 사이 시한이 늘었을 수 있다
                worker.join(left)
        with self._lock:  # 닫으면 그 뒤 어떤 도구 호출도 Gateway에 닿지 않는다
            slot.open = False
            if self._slot is slot:
                self._slot = None
            slot.permits.clear()
        cancel.set()
        timed_out = worker is not None and worker.is_alive()

        decision = c.Decision(
            source=self.source,
            calls=slot.calls,
            input_tokens=slot.input_tokens,
            output_tokens=slot.output_tokens,
            cost_usd=slot.cost_usd,
            latency_s=time.monotonic() - t0,
        )
        if agent is not None:
            decision.talk = _talk(agent)
        if not timed_out and agent is not None:
            decision.note = self._reason(agent)
        if slot.action is not None:
            decision.action, decision.result = slot.action, slot.result
        elif timed_out:
            decision.handoff = c.TIMEOUT
            decision.note = f"no accepted action within {slot.deadline - t0:.1f} s"
        elif "error" in box:
            exc = box["error"]
            decision.handoff = c.ERROR
            decision.note = f"{type(exc).__name__}: {exc}"[:_NOTE_MAX]
        elif slot.gateway_error:
            decision.handoff = c.ERROR
            decision.note = f"gateway {slot.gateway_error}"[:_NOTE_MAX]
        elif slot.budget_stop:
            decision.handoff = c.BUDGET
        else:
            decision.handoff = c.NO_ACTION  # 도구를 고르지 않았거나 고른 도구가 모두 거절됨
            decision.result = slot.last_result
        self.ledger.record(decision)
        return decision
