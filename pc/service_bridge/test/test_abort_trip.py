# ---- 개발자 강제 종료 스크립트(abort_trip) 시험: 가짜 웹(127.0.0.1:0)에 붙여 POST 수 · 키 · 본문 · 종료 코드를 본다 ----
from __future__ import annotations

import io
import json
import subprocess
import sys
import threading
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

from service_bridge.tools import abort_trip as at

SCRIPT = Path(at.__file__)
STATEMENT = "팔 멈춤 · 작업 구역 빔 확인"


def make_snapshot():
    return {
        "trips": [
            {"trip_id": "T-1", "order_id": 1, "status": "FILLING", "robot_id": "pode_1",
             "items": [{"product_id": 1, "qty_ordered": 3, "qty_placed": 2, "qty_missing": 0},
                       {"product_id": 2, "qty_ordered": 2, "qty_placed": 0, "qty_missing": 0}]},
            {"trip_id": "T-2", "order_id": 2, "status": "HELD", "robot_id": "pode_2",
             "items": [{"product_id": 1, "qty_ordered": 1, "qty_placed": 0, "qty_missing": 0}]},
            {"trip_id": "T-3", "order_id": 3, "status": "RECEIVED", "robot_id": None, "items": []},
        ],
        "robots": [
            {"robot_id": "pode_1", "fsm_state": "WAIT_ARM", "fault": "NONE", "trip_id": "T-1"},
            {"robot_id": "arm_left", "fsm_state": "WORKING", "fault": "COMM_LOST", "trip_id": "T-1"},
            {"robot_id": "arm_right", "fsm_state": "IDLE", "fault": "NONE", "trip_id": None},
        ],
    }


class Fake:
    def __init__(self):
        self.snapshot = make_snapshot()
        self.post_replies = [(202, None)]   # 마지막 것을 되풀이. 202 · None이면 키를 request_id로 돌려줌
        self.get_replies = [(200, {"result": "ACCEPTED", "final_result": "ACCEPTED", "trip_status": "PARTIAL"})]
        self.log = []
        self.url = ""

    def posts(self):
        return [r for r in self.log if r["method"] == "POST"]

    def gets(self):
        return [r for r in self.log if r["method"] == "GET"]


def _next(replies):
    return replies.pop(0) if len(replies) > 1 else replies[0]


@pytest.fixture
def fake_web():
    fake = Fake()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, status, body):
            data = json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            fake.log.append({"method": "GET", "path": self.path, "headers": dict(self.headers), "body": None})
            if self.path.startswith("/api/snapshot"):
                return self._send(200, fake.snapshot)
            status, body = _next(fake.get_replies)
            self._send(status, body)

        def do_POST(self):
            raw = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            fake.log.append({"method": "POST", "path": self.path, "headers": dict(self.headers),
                             "body": json.loads(raw)})
            status, body = _next(fake.post_replies)
            if body is None:
                body = {"request_id": self.headers.get("Idempotency-Key"), "command": "force_partial",
                        "target": "T-1", "result": "SENT", "reason": "", "final_result": ""}
            self._send(status, body)

    srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
    fake.url = f"http://127.0.0.1:{srv.server_address[1]}"
    t = threading.Thread(target=lambda: srv.serve_forever(poll_interval=0.01), daemon=True)
    t.start()
    yield fake
    srv.shutdown()
    srv.server_close()
    t.join(timeout=5)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 1.0
        return self.t


def run(fake, args, inputs=(), account=True):
    it = iter(inputs)
    asked = []

    def input_fn(prompt=""):
        asked.append(prompt)
        return next(it)

    out = io.StringIO()
    argv = ["--url", fake.url] + (["--account", "3"] if account else []) + list(args)
    code = at.main(argv, input_fn=input_fn, out=out, sleep=lambda s: None, clock=Clock())
    return code, out.getvalue(), asked


@pytest.fixture(autouse=True)
def no_env(monkeypatch):
    monkeypatch.delenv("IPONIC_WEB_URL", raising=False)
    monkeypatch.delenv("IPONIC_ADMIN_ACCOUNT", raising=False)


def test_candidates_join_arm_and_trip():
    cs = at.candidates(make_snapshot())
    assert [c.trip_id for c in cs] == ["T-1", "T-2"]
    c1, c2 = cs
    assert (c1.status, c1.pode, c1.arm, c1.arm_fault, c1.placed, c1.ordered) == \
        ("FILLING", "pode_1", "arm_left", "COMM_LOST", 2, 5)
    assert (c2.status, c2.arm, c2.arm_fault) == ("HELD", "", "")


def test_empty_input_sends_nothing(fake_web):
    code, out, _ = run(fake_web, [], ["1", ""])
    assert code == 1
    assert fake_web.posts() == []


def test_note_length_rule(fake_web):
    code, out, _ = run(fake_web, [], ["1", "2", "    ", "IK실패", "계획 실패함"])
    assert code == 0
    assert len(fake_web.posts()) == 1
    assert fake_web.posts()[0]["body"]["confirm"]["note"] == "계획 실패함"


def test_note_three_short_sends_nothing(fake_web):
    code, _, _ = run(fake_web, [], ["1", "2", "    ", "IK실패", "abc"])
    assert code == 1
    assert fake_web.posts() == []


def test_confirm_fields_and_via(fake_web):
    code, out, _ = run(fake_web, [], ["1", "2", "  계획 실패함  "])
    assert code == 0
    (p,) = fake_web.posts()
    assert p["path"] == "/api/admin/commands/force_partial"
    uuid.UUID(p["headers"]["Idempotency-Key"])
    assert p["body"]["via"] == "script"
    assert p["body"]["account_id"] == 3 and p["body"]["trip_id"] == "T-1"
    assert p["body"]["confirm"] == {"method": "interactive", "stage": "PLAN", "note": "계획 실패함",
                                    "arm": "arm_left", "statement": STATEMENT}
    assert "팔이 멈추고 작업 구역이 빈 것을 눈으로 확인한 뒤에만 계속하세요. (그만두려면 Enter)" in out
    assert "어느 단계에서 멈춘 것으로 추측되나요?" in out


def test_network_error_resends_with_same_key(fake_web):
    fake_web.post_replies = [(503, {"code": "BUSY", "message": "x", "detail": {}}),
                             (503, {"code": "BUSY", "message": "x", "detail": {}}), (202, None)]
    code, _, _ = run(fake_web, [], ["1", "2", "계획 실패함"])
    assert code == 0
    ps = fake_web.posts()
    assert len(ps) == 3
    assert len({p["headers"]["Idempotency-Key"] for p in ps}) == 1


def test_503_exhausted_is_unknown(fake_web):
    fake_web.post_replies = [(503, {"code": "BUSY", "message": "x", "detail": {}})]
    code, out, _ = run(fake_web, [], ["1", "2", "계획 실패함"])
    assert code == 3
    assert len(fake_web.posts()) == 6
    assert "--status" in out


def test_4xx_is_not_resent(fake_web):
    fake_web.post_replies = [(404, {"code": "UNKNOWN_TRIP", "message": "없음", "detail": {}})]
    code, out, _ = run(fake_web, [], ["1", "2", "계획 실패함"])
    assert code == 1
    assert len(fake_web.posts()) == 1
    assert "UNKNOWN_TRIP" in out


def test_wait_stops_on_final_result(fake_web):
    fake_web.get_replies = [(200, {"result": "SENT", "final_result": ""}),
                            (200, {"result": "SENT", "final_result": ""}),
                            (200, {"result": "ACCEPTED", "final_result": "ACCEPTED", "trip_status": "PARTIAL"})]
    code, out, _ = run(fake_web, [], ["1", "2", "계획 실패함"])
    assert code == 0
    assert "PARTIAL" in out
    assert len([g for g in fake_web.gets() if "/commands/" in g["path"]]) == 3


def test_wait_limit_gives_unknown_and_status_hint(fake_web):
    fake_web.get_replies = [(200, {"result": "ACCEPTED", "final_result": ""})]
    code, out, _ = run(fake_web, ["--wait", "3"], ["1", "2", "계획 실패함"])
    assert code == 3
    assert "--status" in out


def test_rejected_and_unconfirmed_codes(fake_web):
    flags = ["--trip", "T-1", "--stage", "plan", "--note", "계획 실패함"]
    fake_web.get_replies = [(200, {"result": "REJECTED", "final_result": "REJECTED", "reason": "FORCE_NOT_HELD"})]
    code, out, _ = run(fake_web, flags)
    assert code == 1 and "FORCE_NOT_HELD" in out
    fake_web.get_replies = [(200, {"result": "UNCONFIRMED", "final_result": "UNCONFIRMED"})]
    code, out, _ = run(fake_web, flags)
    assert code == 3 and "--status" in out


def test_trip_not_in_list_sends_nothing(fake_web):
    code, out, _ = run(fake_web, ["--trip", "T-없음"])
    assert code == 1
    assert fake_web.posts() == []


def test_flag_mode(fake_web):
    code, _, asked = run(fake_web, ["--trip", "T-1", "--stage", "plan", "--note", "계획 실패함"])
    assert code == 0 and asked == []
    assert fake_web.posts()[0]["body"]["confirm"]["method"] == "flag"
    assert fake_web.posts()[0]["body"]["confirm"]["stage"] == "PLAN"
    n = len(fake_web.posts())
    code, _, _ = run(fake_web, ["--trip", "T-1", "--stage", "plan", "--note", "짧음"])
    assert code == 1
    assert len(fake_web.posts()) == n


def test_unknown_arm_warning_still_sends(fake_web):
    fake_web.snapshot["trips"].append({"trip_id": "T-9", "order_id": 9, "status": "FILLING",
                                       "robot_id": "pode_3", "items": []})
    code, out, _ = run(fake_web, ["--trip", "T-9", "--stage", "unknown", "--note", "앱이 죽음"])
    assert code == 0
    assert "팔을 알 수 없습니다(fleet 상태가 브리지에 오지 않을 수 있음). 현장의 두 팔을 모두 확인하세요." in out
    (p,) = fake_web.posts()
    assert p["body"]["confirm"]["arm"] == ""


def test_normal_arm_advice(fake_web):
    fake_web.snapshot["robots"][1]["fault"] = "NONE"
    code, out, _ = run(fake_web, ["--trip", "T-1", "--stage", "plan", "--note", "계획 실패함"])
    assert "앱이 살아 있으면 앱의 개발자 강제 종료를 쓰세요. fleet이 거절할 수 있습니다." in out


def test_status_mode_only_gets(fake_web):
    code, out, _ = run(fake_web, ["--status", str(uuid.uuid4())], account=False)
    assert code == 0
    assert fake_web.posts() == []
    assert len(fake_web.gets()) >= 1


def test_snapshot_unreachable_sends_nothing():
    out = io.StringIO()
    url = "http://127.0.0.1:1"
    code = at.main(["--url", url, "--account", "3"], input_fn=lambda p="": "", out=out,
                   sleep=lambda s: None, clock=Clock())
    assert code == 1
    assert url in out.getvalue()


def test_no_candidates(fake_web):
    fake_web.snapshot = {"trips": [], "robots": []}
    code, out, _ = run(fake_web, [])
    assert code == 1
    assert out.strip()
    assert fake_web.posts() == []


def test_account_missing_is_usage_error(fake_web):
    code, _, _ = run(fake_web, [], account=False)
    assert code == 2
    assert fake_web.log == []


def test_runs_without_service_bridge_imports():
    r = subprocess.run([sys.executable, "-I", str(SCRIPT), "--help"], timeout=10,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
