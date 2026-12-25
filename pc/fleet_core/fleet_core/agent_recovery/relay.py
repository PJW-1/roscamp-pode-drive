"""모델 중계: 로봇의 에이전트가 보낸 모델 요청에 진짜 키를 붙여 넘긴다. 키는 이 프로그램이 도는 관제 PC에만 있다.

로봇은 진짜 키 대신 표(AGENT_RELAY_TOKEN)를 보낸다. 같은 망의 다른 사람이 쓰지 못하게 표가 맞고, 정한 모델 ·
글 길이 · 판의 요청 수 안일 때만 넘긴다. 표는 암호화되지 않은 채 망을 지나므로 판마다 새로 만들고, 요청 수 상한이
새어 나갔을 때의 비용을 막는다. 키 · 표 · 요청 내용은 어디에도 찍지 않는다.

    AGENT_RELAY_TOKEN=... python -m fleet_core.agent_recovery.relay --host 0.0.0.0 --env-dir <.env가 있는 폴더>
"""
from __future__ import annotations

import argparse
import hmac
import http.client
import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

UPSTREAM = "https://api.anthropic.com"
PATH = "/v1/messages"
MAX_BODY, MAX_TOKENS, MIN_TOKEN_CHARS = 256 * 1024, 2048, 16
WAIT_S = 15.0  # 윗단 응답을 기다리는 상한(판단 시한 agent_timeout_s 12 s보다 길다)
_PASS_UP = ("anthropic-version", "anthropic-beta", "accept")
_PASS_DOWN = ("content-type", "request-id", "retry-after")


class Relay(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, token: str, key: str, models=("claude-opus-5-6",), cap: int = 60,
                 upstream: str = UPSTREAM):
        if len(token) < MIN_TOKEN_CHARS:
            raise ValueError(f"the relay token needs at least {MIN_TOKEN_CHARS} characters")
        if not key:
            raise ValueError("no model key")
        self.token, self._key, self.models, self.cap = token.encode(), key, tuple(models), cap
        self.upstream, self.calls = urlsplit(upstream), 0
        self._lock = threading.Lock()
        super().__init__(address, _Handler)

    def take_call(self) -> bool:
        with self._lock:
            if self.calls >= self.cap:
                return False
            self.calls += 1
            return True

    def ask(self, path: str, body: bytes, headers: dict) -> tuple[http.client.HTTPConnection, http.client.HTTPResponse]:
        make = http.client.HTTPSConnection if self.upstream.scheme == "https" else http.client.HTTPConnection
        conn = make(self.upstream.netloc, timeout=WAIT_S)
        try:
            conn.request("POST", path, body, {**headers, "content-type": "application/json", "x-api-key": self._key})
            return conn, conn.getresponse()
        except BaseException:
            conn.close()
            raise


class _Handler(BaseHTTPRequestHandler):
    server: Relay
    timeout = WAIT_S

    def log_message(self, *args) -> None:  # 요청 줄 · 헤더를 찍지 않는다
        pass

    def _say(self, status: int, body: dict) -> None:
        data = json.dumps(body).encode()
        self.send_response(status)
        self.send_header("content-type", "application/json")
        self.send_header("content-length", str(len(data)))
        self.send_header("connection", "close")
        self.end_headers()
        self.wfile.write(data)
        self.close_connection = True

    def _refuse(self, status: int, why: str) -> None:
        print(f"relay: refused {status} {why}", flush=True)
        self._say(status, {"type": "error", "error": {"type": "relay_refused", "message": why}})

    def do_GET(self) -> None:
        if self.path == "/health":
            self._say(200, {"ok": True, "calls": self.server.calls, "cap": self.server.cap})
        else:
            self._refuse(404, "unknown path")

    def do_POST(self) -> None:
        if not hmac.compare_digest(self.headers.get("x-api-key", "").encode(), self.server.token):
            return self._refuse(401, "wrong relay token")
        if urlsplit(self.path).path != PATH:
            return self._refuse(404, "unknown path")
        size = self.headers.get("content-length", "")
        if not size.isdigit() or not 0 < int(size) <= MAX_BODY:
            return self._refuse(413, "bad request size")
        body = self.rfile.read(int(size))
        why = self._wrong(body)
        if why:
            return self._refuse(400, why)
        if not self.server.take_call():
            return self._refuse(429, "call cap reached")
        try:
            up = {name: self.headers[name] for name in _PASS_UP if self.headers.get(name)}
            conn, answer = self.server.ask(self.path, body, up)
        except (OSError, http.client.HTTPException) as exc:
            return self._refuse(502, f"no answer from the model service ({type(exc).__name__})")
        try:
            self._stream(answer)
        finally:
            conn.close()

    def _wrong(self, body: bytes) -> str:
        try:
            ask = json.loads(body)
        except ValueError:
            return "not json"
        if not isinstance(ask, dict) or ask.get("model") not in self.server.models:
            return "model not allowed"
        n = ask.get("max_tokens")
        return "" if type(n) is int and 0 < n <= MAX_TOKENS else f"max_tokens must be 1 to {MAX_TOKENS}"

    def _stream(self, answer: http.client.HTTPResponse) -> None:
        print(f"relay: call {self.server.calls}/{self.server.cap} -> {answer.status}", flush=True)
        self.send_response(answer.status)
        for name in _PASS_DOWN:
            if answer.headers.get(name):
                self.send_header(name, answer.headers[name])
        self.send_header("connection", "close")
        self.end_headers()
        self.close_connection = True
        try:
            while chunk := answer.read1(8192):  # 받는 대로 넘긴다(모델 답은 조각으로 온다)
                self.wfile.write(chunk)
                self.wfile.flush()
        except (OSError, http.client.HTTPException) as exc:  # 어느 쪽이든 끊김: 로봇의 판단은 자기 시한으로 끝난다
            print(f"relay: stream cut ({type(exc).__name__})", flush=True)


def main(argv=None) -> int:
    from .advisor import load_env

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="127.0.0.1", help="로봇이 닿게 하려면 관제 PC의 주소나 0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--env-dir", default=".", help=".env(ANTHROPIC_API_KEY)가 있는 폴더")
    ap.add_argument("--model", action="append", help="넘길 모델(여러 번). 기본 claude-opus-5-6")
    ap.add_argument("--cap", type=int, default=60, help="이 프로그램이 도는 동안의 요청 수 상한")
    a = ap.parse_args(argv)
    if not load_env(a.env_dir):
        print("relay: no ANTHROPIC_API_KEY in the environment or .env", file=sys.stderr)
        return 1
    try:
        relay = Relay((a.host, a.port), os.environ.get("AGENT_RELAY_TOKEN", ""),
                      os.environ["ANTHROPIC_API_KEY"].strip(), a.model or ("claude-opus-5-6",), a.cap)
    except (ValueError, OSError) as exc:
        print(f"relay: {exc}", file=sys.stderr)
        return 2
    print(f"relay: listening on {a.host}:{relay.server_address[1]}, cap {a.cap}", flush=True)
    try:
        relay.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
