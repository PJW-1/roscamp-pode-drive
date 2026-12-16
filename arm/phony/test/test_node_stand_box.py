"""교환과 세우기가 한 팔 · 한 비상정지를 함께 쓰는지. 세우기 프로세스 자리에는 작은 대역을 쓴다(torch 필요 없음)."""
import os
import sys
import time
import uuid
from pathlib import Path

import pytest
from fleet_interfaces.msg import ArmState
from phony_bench import Bench, setup_environment, wait_until

pytest.importorskip("arm_stand_box")

ESTOP, IDLE, ERROR = ArmState.STATE_ESTOP, ArmState.STATE_IDLE, ArmState.STATE_ERROR
# mode 파일의 내용대로: run = 정지 요청을 기다림, 그 밖 = 바로 그 결과를 냄
STAND_IN = """#!{python}
import json, sys
say = lambda **e: print(json.dumps(e), flush=True)
open({folder!r} + "/runs", "a").write("x")
say(event="phase", phase="DETECTING")
mode = json.load(open({folder!r} + "/mode"))
if mode == "run":
    say(event="phase", phase="STANDING")
    reason = json.loads(sys.stdin.readline())["stop"]
    open({folder!r} + "/stopped_by", "w").write(reason)
    say(event="result", success=False, reason=reason, code="stop_requested", steps=1, moved=True,
        stop_sent=True, stop_confirmed=True)
else:
    say(event="result", code="x", steps=0, stop_sent=False, stop_confirmed=None, **mode)
"""


@pytest.fixture
def make(tmp_path, monkeypatch):
    made = []

    def start(move_s=0.1, **parameters):
        setup_environment(tmp_path, monkeypatch, move_s)
        script = tmp_path / "worker"
        script.write_text(STAND_IN.format(python=sys.executable, folder=str(tmp_path)))
        script.chmod(0o755)
        set_mode(tmp_path, '"run"')
        bench = Bench(tmp_path, **{"stand_box_enabled": True, "stand_box_python": str(script),
                                   **parameters})
        made.append(bench)
        bench.estop(False)
        bench.mode()
        return bench

    yield start
    for bench in made:
        bench.close()


def set_mode(folder, text):
    (folder / "mode").write_text(text)


def answer(goal):
    status, r = goal.result()
    return status, r.success, r.reason


def runs(folder):
    path = Path(folder) / "runs"
    return len(path.read_text()) if path.exists() else 0


def test_off_by_default(make):
    bench = make(stand_box_enabled=False)
    assert not bench.stand_client.wait_for_server(timeout_sec=1.0)


def test_a_stop_ends_a_stand_and_nothing_resumes(make, tmp_path):
    bench = make()
    goal = bench.stand()
    wait_until(lambda: "STANDING" in goal.phases)
    assert bench.state().state == ArmState.STATE_PICKING
    pressed = time.monotonic()
    bench.estop(True)
    assert answer(goal) == ("ABORTED", False, "ESTOP")
    assert time.monotonic() - pressed < 1.0
    assert (tmp_path / "stopped_by").read_text() == "ESTOP"
    assert bench.state().state == ESTOP
    assert answer(bench.stand()) == ("ABORTED", False, "ESTOP")
    bench.estop(False)
    assert bench.state().state == ERROR
    time.sleep(0.5)
    assert runs(tmp_path) == 1
    assert answer(bench.stand())[2] == "NOT_READY"


def test_a_quick_release_does_not_save_the_stopped_stand(make, tmp_path):
    bench = make()
    goal = bench.stand()
    wait_until(lambda: "STANDING" in goal.phases)
    bench.estop(True)
    bench.estop(False)
    assert answer(goal)[2] == "ESTOP"
    assert bench.state().state == ERROR


def test_swap_and_stand_never_run_together(make, tmp_path):
    bench = make(move_s=1.0)
    stand = bench.stand()
    wait_until(lambda: "STANDING" in stand.phases)
    assert bench.swap().result()[1].reason == "NOT_READY"
    assert bench.arm() == []
    stand.cancel()
    assert answer(stand) == ("CANCELED", False, "CANCELED")
    assert bench.lock(False)[0] and bench.lock(True)[0]
    swap = bench.swap()
    bench.wait_moves(1)
    assert answer(bench.stand())[2] == "NOT_READY"
    assert runs(tmp_path) == 1
    swap.cancel()


def test_the_arm_left_at_the_box_blocks_the_next_job(make, tmp_path):
    """세우기에 성공해도 팔은 상자 옆에 있다. 사람이 치우기 전에는 교환을 시작하지 않는다."""
    bench = make()
    set_mode(tmp_path, '{"success": true, "reason": "", "moved": true}')
    assert answer(bench.stand()) == ("SUCCEEDED", True, "")
    assert bench.state().state == ERROR
    assert bench.swap().result()[1].reason == "NOT_READY"
    assert bench.arm() == []
    bench.lock(False)
    bench.lock(True)
    assert bench.state().state == IDLE


@pytest.mark.parametrize("reason, expected", [("NOT_READY", "NOT_READY"),
                                              ("STAND_FAILED", "PICK_FAILED")])
def test_reasons_are_contract_names(make, tmp_path, reason, expected):
    bench = make()
    set_mode(tmp_path, f'{{"success": false, "reason": "{reason}", "moved": false}}')
    assert answer(bench.stand()) == ("ABORTED", False, expected)
    assert bench.state().state == IDLE, "the arm never moved"


def test_the_same_request_is_not_run_twice_even_after_a_stop(make, tmp_path):
    bench = make()
    request_id = str(uuid.uuid4())
    bench.estop(True)
    assert answer(bench.stand(request_id))[2] == "ESTOP"
    bench.estop(False)
    assert answer(bench.stand(request_id))[2] == "ESTOP", "an old request must not start later"
    assert runs(tmp_path) == 0


def test_the_lock_also_stops_a_stand(make, tmp_path):
    bench = make()
    bench.lock(False)
    assert answer(bench.stand())[2] == "LOCK_RELEASED"
    assert runs(tmp_path) == 0


def test_with_the_real_worker_and_a_fake_robot(make, tmp_path):
    """진짜 세우기 프로세스로 한 번: STAND_BOX_PYTHON에 전용 가상환경의 python을 줄 때만."""
    python = os.environ.get("STAND_BOX_PYTHON")
    if not python:
        pytest.skip("set STAND_BOX_PYTHON to the stand_box venv python")
    stand_box = Path(__file__).resolve().parents[2] / "arm_stand_box"
    sys.path.insert(0, str(stand_box / "test"))
    from fake_relay import FakeRelay
    relay = FakeRelay("--max-step-deg", "30", "--dry-run-deg-per-s", "40")
    (tmp_path / "box.json").write_text('[{"pos_m": [0.2732, -0.05, 0.03], "quat_wxyz": [1, 0, 0, 0]}]')
    config = tmp_path / "stand.toml"
    config.write_text(f'profile = "ep20s_b1"\nlog_dir = "{tmp_path}/log"\n[robot]\n'
                      f'host = "127.0.0.1"\nport = {relay.port}\n[box]\nsource = "replay"\n'
                      f'replay_file = "{tmp_path}/box.json"\n')
    try:
        bench = make(stand_box_python=python, stand_box_config=str(config))
        goal = bench.stand()
        wait_until(lambda: "STANDING" in goal.phases, 40)
        time.sleep(0.3)
        pressed = time.monotonic()
        bench.estop(True)
        assert answer(goal) == ("ABORTED", False, "ESTOP")
        print("stop to result", round(time.monotonic() - pressed, 3), "s")
        robot = relay.state()
        assert robot["moving"] is False and robot["log"][-1][0] == "stop"
        sent = len(robot["log"])
        bench.estop(False)
        assert bench.state().state == ERROR
        time.sleep(1.0)
        assert len(relay.state()["log"]) == sent
    finally:
        relay.close()
