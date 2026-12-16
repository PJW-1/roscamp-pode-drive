"""Pi 스크립트의 정지: 실제 remote.py와 pi_scripts를 가짜 ssh · 가짜 로봇팔로 돌린다."""
import json
import os
import sys
import time
from pathlib import Path

import pytest
from phony import remote

HERE = Path(__file__).resolve().parent
PUT = dict(side="LEFT", safe_name="SAFE", safe_angles=[10.0] * 6, pick_name="PICK",
           pick_angles=[20.0] * 6, amr_place_angles=[30.0] * 6)
TRAJ = dict(side="LEFT", level=2, plan=[{"op": "move", "name": "A", "angles": [10.0] * 6},
                                        {"op": "move", "name": "B", "angles": [20.0] * 6}])
SCRIPTS = [("take_full.py", {}), ("put_empty.py", PUT), ("put_empty_traj.py", TRAJ)]


@pytest.fixture
def arm(tmp_path, monkeypatch):
    log = tmp_path / "arm.jsonl"
    monkeypatch.setenv("PATH", f"{HERE / 'fake_pi/bin'}:{os.environ['PATH']}")
    monkeypatch.setenv("PYTHONPATH", str(HERE / "fake_pi"))
    monkeypatch.setenv("FAKE_ARM_LOG", str(log))
    monkeypatch.setenv("FAKE_ARM_MOVE_S", "1.0")
    return lambda: [json.loads(x) for x in log.read_text().splitlines()] if log.exists() else []


def moving(arm):
    return any(r["cmd"] == "move" for r in arm())


@pytest.mark.parametrize("script, params", SCRIPTS)
def test_stop_halts_the_arm_and_is_confirmed(arm, script, params):
    lines, pressed = [], []

    def should_stop():
        if moving(arm) and not pressed:
            pressed.append(time.monotonic())
        return bool(pressed)

    code, canceled = remote.run("nobody@fake-pi", sys.executable, script, params, lines.append,
                                should_stop)
    assert canceled and code != 0
    rows = arm()
    assert [r["cmd"] for r in rows].count("move") == 1, "no further move after the stop"
    assert rows[-1]["cmd"] == "stop" and rows[-1]["t"] - pressed[0] < 0.5
    # 출력보다 정지가 먼저다: 오류 줄은 정지 확인 줄 뒤에 온다.
    stopped = next(i for i, x in enumerate(lines) if "[PHONY_STOPPED]" in x)
    assert stopped < next(i for i, x in enumerate(lines) if "ERROR" in x)


@pytest.mark.parametrize("script, params", SCRIPTS)
def test_a_lost_connection_halts_the_arm(arm, monkeypatch, script, params):
    """Ctrl-C가 닿지 않아 PC가 ssh를 끊으면, Pi 스크립트가 SIGHUP을 받고 팔을 세운다."""
    monkeypatch.setenv("FAKE_SSH_DEAF", "1")
    monkeypatch.setenv("FAKE_ARM_MOVE_S", "30")
    lines = []
    started = time.monotonic()
    _, canceled = remote.run("nobody@fake-pi", sys.executable, script, params, lines.append,
                             lambda: moving(arm))
    assert canceled and time.monotonic() - started < 10
    assert not any("[PHONY_STOPPED]" in x for x in lines), "the PC must not claim a confirmed stop"
    deadline = time.monotonic() + 5
    while arm()[-1]["cmd"] != "stop":
        assert time.monotonic() < deadline
        time.sleep(0.02)
