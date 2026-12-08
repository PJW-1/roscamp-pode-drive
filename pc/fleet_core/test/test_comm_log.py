# ---- comm_log 줄 만들기 시험 (스레드 · 파일 없이) ----
import os
from types import SimpleNamespace

import pytest

from fleet_core.common import comm_log
from fleet_core.common.comm_log import NULL_COMM_LOG, CommLog

FIELDS = ["v", "ts", "seq", "host", "node", "boot_id", "up_s", "system_mode", "kind", "side",
          "name", "target", "ref", "attempt", "phase", "result", "reason", "ms", "limit_ms"]


class FakeLogger:
    def __init__(self, sink):
        self._sink = sink

    def warning(self, msg):
        self._sink.append(msg)


class FakeNode:
    def __init__(self, params=None):
        self.params = dict(params or {})
        self.warnings = []
        self.declared = []

    def get_name(self):
        return "fake"

    def get_logger(self):
        return FakeLogger(self.warnings)

    def has_parameter(self, n):
        return n in self.params

    def declare_parameter(self, n, default):
        self.declared.append(n)
        self.params[n] = default

    def get_parameter(self, n):
        return SimpleNamespace(value=self.params[n])


class FakeFuture:
    def __init__(self):
        self._cbs = []
        self._res = None
        self._exc = None

    def add_done_callback(self, cb):
        self._cbs.append(cb)

    def result(self):
        if self._exc:
            raise self._exc
        return self._res

    def finish(self, resp):
        self._res = resp
        for cb in list(self._cbs):
            cb(self)

    def fail(self, exc):
        self._exc = exc
        for cb in list(self._cbs):
            cb(self)


class FakeClient:
    def __init__(self, ready):
        self.ready = ready

    def service_is_ready(self):
        return self.ready


class Clock:
    def __init__(self, wall=1765500000.0, mono=100.0):
        self._wall = wall
        self._mono = mono

    def wall(self):
        return self._wall

    def mono(self):
        return self._mono

    def move(self, dt):
        self._wall += dt
        self._mono += dt


def resp(**kw):
    return SimpleNamespace(**kw)


@pytest.fixture
def env():
    clk = Clock()
    out = []
    node = FakeNode()
    log = CommLog(node, mode=lambda: "TEST", boot_id="b1", wall=clk.wall, mono=clk.mono,
                  sink=out, thread=False)
    return SimpleNamespace(clk=clk, out=out, node=node, log=log)


def send(e, name="report_trip", dt=10.0, **kw):
    e.clk.move(dt)
    f = FakeFuture()
    e.log.sent(f, name, **kw)
    return f


def test_header_first(env, monkeypatch):
    assert env.out[0]["kind"] == "header"
    assert env.out[0]["v"] == 1
    assert env.out[0]["seq"] == 0
    assert env.out[0]["node"] == "fake"
    assert env.out[0]["boot_id"] == "b1"
    assert env.out[0]["ros_domain_id"] == os.environ.get("ROS_DOMAIN_ID", "")
    assert env.out[0]["discovery_server"] == os.environ.get("ROS_DISCOVERY_SERVER", "")
    monkeypatch.setenv("ROS_DOMAIN_ID", "45")
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    out = []
    CommLog(FakeNode(), mode=lambda: "TEST", boot_id="b2", sink=out, thread=False)
    assert out[0]["ros_domain_id"] == "45"
    assert out[0]["discovery_server"] == ""


def test_answer_ok_line(env):
    env.clk._mono += 10.0   # 보낼 때 벽시계는 1765500000.0 그대로, mono만 110.0
    f = send(env, dt=0.0, ref="T1#1.2", limit_ms=3000)
    env.clk._mono += 0.25
    f.finish(resp(accepted=True, reason=""))
    assert len(env.out) == 2
    line = env.out[1]
    assert list(line) == FIELDS
    assert line["seq"] == 1
    assert line["kind"] == "srv"
    assert line["side"] == "client"
    assert line["phase"] == "answer"
    assert line["result"] == "OK"
    assert line["attempt"] == 1
    assert line["ms"] == 250.0
    assert line["limit_ms"] == 3000
    assert line["system_mode"] == "TEST"
    assert line["up_s"] == 10.0
    assert line["ts"] == "2025-12-12T00:40:00.000+00:00"


def test_rejected_reason_truncated(env):
    f = send(env)
    f.finish(resp(accepted=False, reason="x" * 300))
    assert env.out[1]["result"] == "REJECTED"
    assert len(env.out[1]["reason"]) == 200


def test_response_without_accepted_is_ok(env):
    f = send(env)
    f.finish(resp())
    assert env.out[1]["result"] == "OK"
    assert env.out[1]["reason"] == ""


def test_exception_is_error(env):
    f = send(env)
    f.fail(RuntimeError("gone"))
    assert env.out[1]["result"] == "ERROR"
    assert "gone" in env.out[1]["reason"]


def test_dropped_then_late_answer_writes_once(env):
    f = send(env, dt=0.0)
    env.clk.move(2.0)
    env.log.dropped(f, "TIMEOUT")
    assert env.out[1]["phase"] == "drop"
    assert env.out[1]["result"] == "TIMEOUT"
    assert env.out[1]["ms"] == 2000.0
    f.finish(resp(accepted=True, reason=""))
    assert len(env.out) == 2


def test_answer_then_dropped_writes_once(env):
    f = send(env)
    f.finish(resp(accepted=True, reason=""))
    env.log.dropped(f, "TIMEOUT")
    assert len(env.out) == 2


def test_attempt_counts_until_answer(env):
    def attempts():
        return [ln["attempt"] for ln in env.out[1:]]

    for result in ("TIMEOUT", "TIMEOUT", "OK"):
        f = send(env, "set_run_mode")
        if result == "TIMEOUT":
            env.log.dropped(f, "TIMEOUT")
        else:
            f.finish(resp(accepted=True, reason=""))
    assert attempts() == [1, 2, 3]
    f = send(env, "set_run_mode")
    f.finish(resp(accepted=True, reason=""))
    assert attempts()[-1] == 1
    f = send(env, "set_run_mode", ref="other")
    env.log.dropped(f, "TIMEOUT")
    assert attempts()[-1] == 1


def test_ready_logs_only_on_false_transition(env):
    c = FakeClient(True)
    got = []
    for r in (True, False, False, True, False):
        c.ready = r
        got.append(env.log.ready(c, "submit_trip"))
    assert got == [True, False, False, True, False]
    lines = env.out[1:]
    assert len(lines) == 2
    for ln in lines:
        assert ln["result"] == "NOT_READY"
        assert ln["phase"] == "ready"
        assert ln["ms"] is None
        assert ln["attempt"] is None


def test_sweep_marks_lost_after_limit(env):
    send(env, dt=0.0, limit_ms=3000)
    env.clk.move(119)
    assert env.log.sweep() == 0
    env.clk.move(2)
    assert env.log.sweep() == 1
    assert env.out[1]["result"] == "LOST"
    assert env.out[1]["ms"] is None
    assert env.log._open == {}
    n = len(env.out)
    send(env, dt=0.0, limit_ms=20000)
    env.clk.move(121)
    assert env.log.sweep() == 0
    env.clk.move(80)
    assert env.log.sweep() == 1
    assert len(env.out) == n + 1
    assert env.log._open == {}


def test_disabled_ready_passes_through():
    node = FakeNode({"comm_log": False, "comm_log_dir": "/tmp/x"})
    out = []
    log = CommLog(node, mode=lambda: "TEST", boot_id="b1", sink=out, thread=False)
    assert log.enabled is False
    assert out == []
    assert log.ready(FakeClient(True), "x") is True
    assert log.ready(FakeClient(False), "x") is False
    f = FakeFuture()
    log.sent(f, "x")
    log.dropped(f, "TIMEOUT")
    assert log.sweep() == 0
    log.close()
    assert out == []
    assert node.warnings == ["comm log off (comm_log=false)"]


def test_existing_params_not_redeclared():
    node = FakeNode({"comm_log": True, "comm_log_dir": "~/somewhere"})
    log = CommLog(node, mode=lambda: "TEST", boot_id="b1", sink=[], thread=False)
    assert node.declared == []
    assert log.enabled is True


def test_params_declared_with_defaults_read_at_construction(monkeypatch):
    monkeypatch.setattr(comm_log, "DEFAULT_DIR", "/tmp/patched_dir")
    node = FakeNode()
    CommLog(node, mode=lambda: "TEST", boot_id="b1", sink=[], thread=False)
    assert sorted(node.declared) == ["comm_log", "comm_log_dir"]
    assert node.params["comm_log_dir"] == "/tmp/patched_dir"


def test_default_boot_id_is_unique_12_hex():
    a = CommLog(FakeNode(), mode=lambda: "TEST", sink=[], thread=False)
    b = CommLog(FakeNode(), mode=lambda: "TEST", sink=[], thread=False)
    assert a.boot_id != b.boot_id
    assert len(a.boot_id) == 12
    int(a.boot_id, 16)


def test_null_comm_log():
    assert NULL_COMM_LOG.ready(FakeClient(False), "x") is False
    assert NULL_COMM_LOG.ready(FakeClient(True), "x") is True
    f = FakeFuture()
    NULL_COMM_LOG.sent(f, "x", target="t", ref="r", limit_ms=1)
    NULL_COMM_LOG.dropped(f, "TIMEOUT")
    assert NULL_COMM_LOG.sweep() == 0
    NULL_COMM_LOG.close()
