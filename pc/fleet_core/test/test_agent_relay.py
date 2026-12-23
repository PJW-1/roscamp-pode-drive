"""모델 중계(agent_recovery/relay.py): 표 · 상한 · 키 바꿔 넣기 · 조각 넘기기. 윗단은 이 PC의 가짜 서버다."""
import http.client
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest
from fleet_core.agent_recovery.relay import Relay

TOKEN, KEY = "relay-token-for-tests", "upstream-key-for-tests"
BODY = {"model": "claude-opus-5-5", "max_tokens": 64, "messages": []}


class Upstream(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self):
        self.seen, self.pause_s, up = [], 0.0, self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                body = self.rfile.read(int(self.headers["content-length"]))
                up.seen.append((self.path, dict(self.headers), json.loads(body)))
                self.send_response(200)
                self.send_header("content-type", "text/event-stream")
                self.end_headers()
                self.wfile.write(b"data: one\n\n")
                self.wfile.flush()
                time.sleep(up.pause_s)
                self.wfile.write(b"data: two\n\n")
        super().__init__(("127.0.0.1", 0), Handler)


def serve(server):
    threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True).start()
    return server


@pytest.fixture
def up():
    server = serve(Upstream())
    yield server
    server.shutdown()


@pytest.fixture
def relay(up):
    server = serve(Relay(("127.0.0.1", 0), TOKEN, KEY, cap=2, upstream=f"http://127.0.0.1:{up.server_address[1]}"))
    yield server
    server.shutdown()


def post(relay, body=BODY, token=TOKEN, path="/v1/messages"):
    conn = http.client.HTTPConnection("127.0.0.1", relay.server_address[1], timeout=5)
    conn.request("POST", path, body if isinstance(body, bytes) else json.dumps(body),
                 {"x-api-key": token, "anthropic-version": "2023-06-01", "cookie": "secret"})
    return conn.getresponse()


def test_the_real_key_is_put_in_only_on_the_way_up(relay, up, capfd):
    answer = post(relay)
    assert (answer.status, answer.read()) == (200, b"data: one\n\ndata: two\n\n")
    path, headers, body = up.seen[0]
    low = {k.lower(): v for k, v in headers.items()}
    assert (path, low["x-api-key"], low["anthropic-version"], body) == ("/v1/messages", KEY, "2023-06-01", BODY)
    assert "cookie" not in low and TOKEN not in str(headers)
    out = capfd.readouterr()
    assert KEY not in out.out + out.err and TOKEN not in out.out + out.err


@pytest.mark.parametrize("kw, status", [
    ({"token": "wrong"}, 401), ({"token": ""}, 401), ({"path": "/v1/files"}, 404), ({"body": b""}, 413),
    ({"body": b"{"}, 400), ({"body": b"[]"}, 400), ({"body": {**BODY, "model": "claude-other"}}, 400),
    ({"body": {**BODY, "max_tokens": 5000}}, 400), ({"body": {**BODY, "max_tokens": True}}, 400),
])
def test_what_the_agent_would_not_send_never_leaves_the_pc(relay, up, kw, status):
    assert post(relay, **kw).status == status
    assert not up.seen and relay.calls == 0


def test_the_cap_stops_further_calls(relay, up):
    assert [post(relay).status for _ in range(3)] == [200, 200, 429] and len(up.seen) == 2


def test_pieces_arrive_as_they_come(relay, up):
    up.pause_s = 0.5
    t0 = time.monotonic()
    answer = post(relay)
    assert answer.read1(100).startswith(b"data: one") and time.monotonic() - t0 < 0.4


def test_no_model_service_is_an_error_not_a_hang():
    server = serve(Relay(("127.0.0.1", 0), TOKEN, KEY, upstream="http://127.0.0.1:1"))
    assert post(server).status == 502
    server.shutdown()


def test_health_shows_counts_only(relay):
    conn = http.client.HTTPConnection("127.0.0.1", relay.server_address[1], timeout=5)
    conn.request("GET", "/health")
    assert json.loads(conn.getresponse().read()) == {"ok": True, "calls": 0, "cap": 2}


@pytest.mark.parametrize("token, key", [("", KEY), ("short", KEY), (TOKEN, "")])
def test_it_does_not_start_without_a_token_and_a_key(token, key):
    with pytest.raises(ValueError):
        Relay(("127.0.0.1", 0), token, key)
