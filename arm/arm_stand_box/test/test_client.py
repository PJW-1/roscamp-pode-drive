"""프로세스 관리: 결과 받기, 정지 요청, 먹통 · 갑작스러운 종료 처리. 작은 대역 프로그램을 쓴다(torch 필요 없음)."""
import sys
import time

import pytest
from arm_stand_box import client

HEAD = "import json, sys, time\nsay = lambda **e: print(json.dumps(e), flush=True)\n"
OBEY = HEAD + """
say(event='phase', phase='STANDING')
reason = json.loads(sys.stdin.readline())['stop']
say(event='result', success=False, reason=reason, code='stop_requested', steps=0)
"""
DEAF = HEAD + "say(event='phase', phase='STANDING')\ntime.sleep(60)\n"
CRASH = HEAD + "say(event='phase', phase='STANDING')\nsys.exit(3)\n"
DONE = HEAD + "say(event='result', success=True, reason='', code='stood', steps=20)\n"


def go(source, stop_reason=lambda: None, timeout_s=20.0):
    events, processes = [], []
    result = client.run([sys.executable, "-c", source], events.append, stop_reason, timeout_s,
                        on_start=processes.append)
    assert processes[0].poll() is not None, "the process must be gone"
    return result, events


def test_the_result_is_passed_on():
    result, _ = go(DONE)
    assert result["success"] is True and result["code"] == "stood"


@pytest.mark.parametrize("reason", ["CANCELED", "ESTOP"])
def test_a_stop_reason_reaches_the_process(reason):
    result, events = go(OBEY, lambda: reason)
    assert result["reason"] == reason
    assert events == [{"event": "phase", "phase": "STANDING"}]


def test_a_timeout_stops_the_process_and_is_a_fault():
    result, _ = go(OBEY, timeout_s=0.5)
    assert (result["reason"], result["code"]) == ("ARM_FAULT", "timeout")


def test_a_process_that_ignores_stop_is_killed(monkeypatch):
    monkeypatch.setattr(client, "STOP_GRACE_S", 0.5)
    started = time.monotonic()
    result, _ = go(DEAF, lambda: "ESTOP")
    assert (result["reason"], result["code"]) == ("ARM_FAULT", "worker_killed")
    assert time.monotonic() - started < 5


def test_a_process_that_dies_is_a_fault():
    result, _ = go(CRASH)
    assert (result["reason"], result["code"]) == ("ARM_FAULT", "worker_died")
    assert result["detail"]["exit_code"] == 3


def test_a_missing_python_is_a_fault():
    result = client.run(["/no/such/python"], print, lambda: None, 1.0)
    assert (result["reason"], result["code"]) == ("ARM_FAULT", "worker_start_failed")
