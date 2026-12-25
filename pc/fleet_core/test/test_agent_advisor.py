"""에이전트 복구 LLM 판단(advisor) · MCP 도구 서버 · 지시문. strands/mcp가 없는 CI에서는 건너뛴다."""
import asyncio
import importlib.util
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from fleet_core.agent_recovery import contract as c

# 모듈 단위 importorskip은 launch_testing 플러그인 아래에서 시험 폴더 전체를 건너뛰게 한다. 표시로만 건너뛴다
HAVE_LLM = all(importlib.util.find_spec(name) for name in ("strands", "mcp"))
pytestmark = pytest.mark.skipif(not HAVE_LLM, reason="strands · mcp are not installed")
if HAVE_LLM:
    from fleet_core.agent_recovery import prompts
    from fleet_core.agent_recovery.advisor import (
        PRICES,
        Advisor,
        AdvisorConfig,
        FakeModel,
        Ledger,
        cost_usd,
        load_env,
        make_anthropic_model,
    )
    from fleet_core.agent_recovery.mcp_tools import build_server


class RecordingGateway:
    """받은 호출을 남기는 가짜 관제 창구. reject에 든 도구는 거절, raise_on이면 예외."""

    def __init__(self, reject=(), raise_on=(), unavailable=(c.RL_ESCAPE,)):
        self.calls = []
        self.reject, self.raise_on, self.unavailable = set(reject), set(raise_on), set(unavailable)
        self._lock = threading.Lock()

    def _do(self, tool, robot, *args):
        with self._lock:
            self.calls.append((tool, robot, args))
        if tool in self.raise_on:
            raise RuntimeError(f"{tool} exploded")
        if tool in self.unavailable:
            return c.ActionResult(c.UNAVAILABLE, "no policy")
        if tool in self.reject:
            return c.ActionResult(c.REJECTED, "fails check")
        return c.ActionResult(c.ACCEPTED, "ok")

    def back_up(self, robot, distance_m):
        return self._do(c.BACK_UP, robot, distance_m)

    def move_to(self, robot, x, y):
        return self._do(c.MOVE_TO, robot, x, y)

    def drive(self, robot, steps):
        return self._do(c.DRIVE, robot, steps)

    def wait(self, robot, seconds):
        return self._do(c.WAIT, robot, seconds)

    def make_way(self, robot, other, to):
        return self._do(c.MAKE_WAY, robot, other, to)

    def relocalize(self, robot):
        return self._do(c.RELOCALIZE, robot)

    def rl_escape(self, robot):
        return self._do(c.RL_ESCAPE, robot)

    def detour(self, robot):
        return self._do(c.DETOUR, robot)


def snap(**kw):
    base = {"robot": "pode1", "role": "transport", "trigger": c.STILL, "pose": {"x": 1.0, "y": 0.5, "yaw_deg": 0}}
    base.update(kw)
    return base


@pytest.fixture
def make_advisor(monkeypatch):
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    made = []

    def _make(gateway=None, model=None, **cfg):
        gw = gateway or RecordingGateway()
        adv = Advisor(AdvisorConfig(**cfg), gw, None, model=model)
        made.append(adv)
        return adv, gw

    yield _make
    for adv in made:
        adv.close()


# ---- MCP 서버 ----
def _call(server, name, args):
    result = asyncio.run(server.call_tool(name, args))
    return result.content[0].text


def test_server_lists_exactly_the_contract_tools():
    server = build_server(RecordingGateway(), lambda: "pode1")
    names = [t.name for t in asyncio.run(server.list_tools())]
    assert sorted(names) == sorted(c.TOOLS)


def test_server_forwards_each_tool_with_the_current_robot():
    gw = RecordingGateway(unavailable=())
    server = build_server(gw, lambda: "pode2")
    assert _call(server, c.BACK_UP, {"distance_m": 0.06}).startswith("accepted")
    _call(server, c.MOVE_TO, {"x": 1.2, "y": 0.4})
    _call(server, c.DRIVE, {"steps": "back 0.10 left 30"})
    _call(server, c.WAIT, {"seconds": 3})
    _call(server, c.MAKE_WAY, {"other_robot": "pode3", "to": c.LEFT})
    _call(server, c.RELOCALIZE, {})
    _call(server, c.RL_ESCAPE, {})
    _call(server, c.DETOUR, {})
    assert gw.calls == [
        (c.BACK_UP, "pode2", (0.06,)),
        (c.MOVE_TO, "pode2", (1.2, 0.4)),
        (c.DRIVE, "pode2", ("back 0.10 left 30",)),
        (c.WAIT, "pode2", (3.0,)),
        (c.MAKE_WAY, "pode2", ("pode3", c.LEFT)),
        (c.RELOCALIZE, "pode2", ()),
        (c.RL_ESCAPE, "pode2", ()),
        (c.DETOUR, "pode2", ()),
    ]


def test_server_reports_rejected_unavailable_and_exceptions():
    gw = RecordingGateway(reject={c.WAIT}, raise_on={c.MOVE_TO})
    server = build_server(gw, lambda: "pode1")
    assert _call(server, c.WAIT, {"seconds": 2}).startswith("rejected: wait")
    assert _call(server, c.RL_ESCAPE, {}).startswith("unavailable")
    text = _call(server, c.MOVE_TO, {"x": 0, "y": 0})
    assert text.startswith("rejected: error RuntimeError")
    # 서버는 살아 있다
    assert _call(server, c.RELOCALIZE, {}).startswith("accepted")


# ---- 지시문 ----
def test_prompt_round_trip_and_known_faults_only():
    s = snap(tried=[{"tool": c.WAIT, "args": {"seconds": 5}, "result": "accepted", "solved": False}])
    assert prompts.parse_snapshot(prompts.render_text(s)) == s
    text = prompts.SYSTEM_PROMPT.lower()
    for word in ("0.12 m/s", "keepout", "box", "relocalize", "fully blocked", "tried"):
        assert word in text
    assert "cmd_vel" not in text and "confirm_clear" not in text


def test_camera_image_is_attached_only_when_the_file_exists(tmp_path):
    img = tmp_path / "cam.png"
    img.write_bytes(b"\x89PNG fake")
    blocks = prompts.render_content(snap(camera={"path": str(img)}))
    assert blocks[1] == {"image": {"format": "png", "source": {"bytes": b"\x89PNG fake"}}}
    assert len(prompts.render_content(snap(camera={"path": str(tmp_path / "none.png")}))) == 1
    assert len(prompts.render_content(snap(camera=None))) == 1


# ---- 가짜 모델로 판단 ----
def test_fake_picks_make_way_for_a_robot_blocker(make_advisor):
    adv, gw = make_advisor()
    assert adv.fake and sorted(adv.tool_names) == sorted(c.TOOLS)
    d = adv.decide(snap(blockers=[{"kind": "robot", "robot": "pode2", "x": 1.2, "y": 0.5, "dist_m": 0.2}]))
    assert d.source == c.FROM_FAKE and d.handoff == ""
    assert d.action == c.Action(c.MAKE_WAY, {"other_robot": "pode2", "to": c.PARKING})
    assert d.result.ok and d.calls == 1 and d.cost_usd == 0
    assert gw.calls == [(c.MAKE_WAY, "pode1", ("pode2", c.PARKING))]
    assert "pode2" in d.note


def test_fake_moves_out_of_a_keepout(make_advisor):
    adv, gw = make_advisor()
    d = adv.decide(snap(trigger=c.PLAN_FAIL, in_keepout=True, keepout_exit={"x": 1.1, "y": 0.62}))
    assert d.action == c.Action(c.MOVE_TO, {"x": 1.1, "y": 0.62})
    assert gw.calls == [(c.MOVE_TO, "pode1", (1.1, 0.62))]


def test_no_room_to_turn_leads_to_a_move_that_makes_room(make_advisor):
    adv, gw = make_advisor()
    moves = [{"steps": "back 0.04", "can_turn_after": False}, {"steps": "back 0.08 left 25", "can_turn_after": True}]
    d = adv.decide(snap(turn_in_place={"now": False, "back_up_m": None}, moves=moves))
    assert d.action == c.Action(c.DRIVE, {"steps": "back 0.08 left 25"})
    assert gw.calls == [(c.DRIVE, "pode1", ("back 0.08 left 25",))]


def test_fake_respects_tried_and_hands_off_when_exhausted(make_advisor):
    adv, gw = make_advisor()
    tried = [
        {"tool": c.BACK_UP, "args": {"distance_m": 0.06}, "result": "accepted", "solved": False},
    ]
    d = adv.decide(snap(tried=tried, free_points=[{"x": 1.3, "y": 0.5, "dir": "front"}]))
    assert d.action == c.Action(c.MOVE_TO, {"x": 1.3, "y": 0.5})
    tried += [
        {"tool": c.MOVE_TO, "args": {"x": 1.3, "y": 0.5}, "result": "accepted", "solved": False},
        {"tool": c.WAIT, "args": {"seconds": 5.0}, "result": "accepted", "solved": False},
    ]
    d = adv.decide(snap(tried=tried, free_points=[{"x": 1.3, "y": 0.5, "dir": "front"}]))
    assert d.action is None and d.handoff == c.NO_ACTION and d.calls == 1
    assert len(gw.calls) == 1


def test_rejected_first_tool_leads_to_a_second_within_the_decision(make_advisor):
    adv, gw = make_advisor(gateway=RecordingGateway(reject={c.RELOCALIZE}))
    d = adv.decide(snap(pose_doubt=True, pose_spread_m=0.03, clearance_m={"back": 0.3}))  # 뒤를 모르면 후진을 고르지 않는다
    assert [t for t, _, _ in gw.calls] == [c.RELOCALIZE, c.BACK_UP]
    assert d.action == c.Action(c.BACK_UP, {"distance_m": 0.06}) and d.calls == 2


def test_three_rejections_stop_without_a_fourth_model_call(make_advisor):
    adv, gw = make_advisor(gateway=RecordingGateway(reject=set(c.TOOLS)))
    d = adv.decide(snap(pose_doubt=True, clearance_m={"back": 0.3}))
    assert c.MAX_TOOL_CALLS == 3 and len(gw.calls) == 3 and d.calls == 3
    assert d.handoff == c.NO_ACTION and d.result.status == c.REJECTED


def test_ledger_counts_fake_calls_and_sources(make_advisor):
    adv, _ = make_advisor()
    adv.decide(snap())
    adv.decide(snap(robot="pode2"))
    led = adv.ledger.to_dict()
    assert led["calls"] == 2 and led["fake_calls"] == 2 and led["cost_usd"] == 0
    assert led["decisions"] == {c.FROM_FAKE: 2} and led["handoffs"] == {}


def test_timeout_hands_off_and_late_tool_never_reaches_the_gateway(make_advisor):
    adv, gw = make_advisor(timeout_s=0.3, fake_delay_s=1.0)
    t0 = time.monotonic()
    d = adv.decide(snap())
    took = time.monotonic() - t0
    assert d.handoff == c.TIMEOUT and d.action is None
    assert took < 0.3 + 0.5
    time.sleep(1.5)  # 늦은 모델 응답이 끝날 때까지
    assert gw.calls == []
    assert adv.ledger.to_dict()["timeouts"] == 1


def test_concurrent_decisions_each_move_their_own_robot(make_advisor):
    adv, gw = make_advisor()
    out = {}
    threads = [threading.Thread(target=lambda r=r: out.__setitem__(r, adv.decide(snap(robot=r)))) for r in ("pode1", "pode2")]
    for t in threads:
        t.start()
    for t in threads:
        t.join(10)
    assert all(out[r].action is not None for r in ("pode1", "pode2"))
    assert sorted(robot for _, robot, _ in gw.calls) == ["pode1", "pode2"]


def test_budget_cap_stops_without_a_model_call(make_advisor):
    adv, gw = make_advisor(call_cap=1)
    assert adv.decide(snap()).action is not None
    d = adv.decide(snap(robot="pode2"))
    assert d.handoff == c.BUDGET and d.calls == 0
    assert adv.ledger.to_dict()["calls"] == 1 and adv.ledger.to_dict()["budget_stops"] == 1
    assert len(gw.calls) == 1


def test_budget_cap_inside_a_decision(make_advisor):
    adv, gw = make_advisor(gateway=RecordingGateway(reject={c.RELOCALIZE}), call_cap=1)
    d = adv.decide(snap(pose_doubt=True))
    assert d.handoff == c.BUDGET and d.calls == 1 and len(gw.calls) == 1


def test_gateway_exception_is_an_error_handoff(make_advisor):
    adv, gw = make_advisor(gateway=RecordingGateway(raise_on=set(c.TOOLS)))
    d = adv.decide(snap())
    assert d.handoff == c.ERROR and "exploded" in d.note
    assert adv.ledger.to_dict()["errors"] == 1


def broken_model():
    class BrokenModel(FakeModel):
        async def stream(self, messages, tool_specs=None, system_prompt=None, **kwargs):
            raise RuntimeError("model down")
            yield
    return BrokenModel()


def test_model_exception_is_an_error_handoff(make_advisor):
    adv, gw = make_advisor(model=broken_model())
    d = adv.decide(snap())
    assert d.handoff == c.ERROR and "model down" in d.note and gw.calls == []


# ---- 진짜 모델 요청(네트워크 없이 요청 모양만) ----
def test_anthropic_request_shape(make_advisor):
    adv, _ = make_advisor()
    model = make_anthropic_model(AdvisorConfig(), "sk-test-not-real")
    specs = [t.tool_spec for t in adv._tools]
    req = model.format_request(
        [{"role": "user", "content": prompts.render_content(snap())}], specs, prompts.SYSTEM_PROMPT
    )
    assert req["model"] == "claude-opus-5-6"
    assert req["max_tokens"] == 2048
    assert req["output_config"] == {"effort": "low"}
    assert sorted(t["name"] for t in req["tools"]) == sorted(c.TOOLS)
    for banned in ("temperature", "top_p", "top_k", "thinking", "tool_choice"):
        assert banned not in req and banned not in req.get("extra_body", {})
    assert model.client.max_retries == 0


class KeepAliveApi(ThreadingHTTPServer):
    """연결을 살려 두는 가짜 Messages API. 물을 때마다 wait 도구 하나를 고른 스트림을 준다."""

    daemon_threads = True

    def __init__(self):
        self.asked = 0
        api = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"  # 응답 뒤에도 연결을 닫지 않는다

            def do_POST(self):
                self.rfile.read(int(self.headers["Content-Length"]))
                api.asked += 1
                events = [
                    {"type": "message_start", "message": {
                        "id": "msg_1", "type": "message", "role": "assistant", "model": "claude-opus-5-6", "content": [],
                        "stop_reason": None, "stop_sequence": None, "usage": {"input_tokens": 1, "output_tokens": 1}}},
                    {"type": "content_block_start", "index": 0,
                     "content_block": {"type": "tool_use", "id": f"toolu_{api.asked}", "name": c.WAIT, "input": {}}},
                    {"type": "content_block_delta", "index": 0,
                     "delta": {"type": "input_json_delta", "partial_json": '{"seconds": 3}'}},
                    {"type": "content_block_stop", "index": 0},
                    {"type": "message_delta", "delta": {"stop_reason": "tool_use", "stop_sequence": None},
                     "usage": {"output_tokens": 5}},
                    {"type": "message_stop"},
                ]
                body = "".join(f"event: {e['type']}\ndata: {json.dumps(e)}\n\n" for e in events).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        super().__init__(("127.0.0.1", 0), Handler)


def test_one_advisor_can_ask_the_real_client_again_and_again(make_advisor, monkeypatch):
    """strands는 판단마다 이벤트 루프를 새로 연다. 앞 판단의 연결을 다시 쓰면 두 번째마다 APIConnectionError가 났다(12-23)."""
    api = KeepAliveApi()
    threading.Thread(target=api.serve_forever, daemon=True).start()
    monkeypatch.setenv("ANTHROPIC_BASE_URL", f"http://127.0.0.1:{api.server_address[1]}")
    try:
        adv, gw = make_advisor(model=make_anthropic_model(AdvisorConfig(), "sk-test-not-real"))
        got = [adv.decide(snap()) for _ in range(3)]
    finally:
        api.shutdown()
        api.server_close()
    assert [(d.action.tool if d.action else None, d.handoff, d.note) for d in got] == [(c.WAIT, "", "")] * 3
    assert api.asked == 3 and [call[0] for call in gw.calls] == [c.WAIT] * 3


# ---- .env ----
def test_load_env_reads_without_overriding_and_hides_the_key(tmp_path, monkeypatch, capsys):
    monkeypatch.delenv("ANTHROPIC_API_KEY", raising=False)
    monkeypatch.setenv("AGENT_TEST_KEEP", "mine")
    (tmp_path / ".env").write_text("ANTHROPIC_API_KEY=secret-value-123\nAGENT_TEST_KEEP=theirs\n")
    assert load_env(tmp_path) is True
    assert os.environ["AGENT_TEST_KEEP"] == "mine"
    assert "secret-value-123" not in capsys.readouterr().out
    monkeypatch.delenv("ANTHROPIC_API_KEY")
    assert load_env(tmp_path / "missing") is False


# ---- 비용 ----
def test_cost_math():
    assert PRICES["claude-opus-5-6"] == PRICES["claude-opus-5-5"] == (4.0, 20.0)  # 앞 모델의 기록도 다시 셀 수 있게 남긴다
    assert cost_usd("claude-opus-5-6", 1_000_000, 100_000) == pytest.approx(4.0 + 2.0)
    assert cost_usd("claude-haiku-5-5", 2000, 500) == pytest.approx(0.0002 + 0.00025)
    assert cost_usd("unknown", 10, 10) == 0
    led = Ledger(5, "claude-sonnet-5-5")
    led.add_usage(1000, 200)
    assert led.to_dict()["cost_usd"] == pytest.approx(0.002 + 0.002)


def test_the_talk_keeps_refused_and_malformed_tool_calls(make_advisor):
    """관제에 닿지 못한 도구(값이 틀린 것)와 관제가 거절한 도구의 답이 모두 기록에 남는다."""
    adv, _ = make_advisor(gateway=RecordingGateway(reject=c.TOOLS))
    d = adv.decide(snap())
    calls = [t for t in d.talk if "tool" in t]
    heard = [t["text"] for t in d.talk if t["by"] == "tool"]
    assert calls and len(heard) == len(calls) and all("fails check" in t for t in heard)
    assert not any("<snapshot>" in str(t) for t in d.talk)  # 보낸 상태는 관제가 따로 적는다
