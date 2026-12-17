"""상자 세우기 노드: fleet이 부르는 액션, 중계 켜고 끄기, 도중에 무언가 죽거나 끊길 때."""
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time
import uuid

import pytest
from arm_stand_box import client, relay
from arm_stand_box import node as stand_node
from arm_stand_box.robot import Robot
from arm_stand_box.settings import PACKAGE
from stand_bench import (
    HERE,
    StandBench,
    hold,
    no_relay_left,
    processes,
    runs,
    set_mode,
    setup_environment,
    wait_until,
    write_files,
)

RELAY = HERE.parent / "pi" / "jetcobot_relay.py"


@pytest.fixture
def make(tmp_path, monkeypatch):
    made = []

    def start(move_s=0.1, **parameters):
        setup_environment(tmp_path, monkeypatch, move_s)
        made.append(StandBench(tmp_path, **parameters))
        return made[-1]

    yield start
    for bench in made:
        bench.close()


# ---- fleet이 받는 답
@pytest.mark.parametrize("result, expected, moved", [
    ('{"success": true, "reason": ""}', ("SUCCEEDED", True, ""), True),
    ('{"success": false, "reason": "STAND_FAILED"}', ("ABORTED", False, "PICK_FAILED"), True),
    ('{"success": false, "reason": "RECOGNITION_ERROR"}', ("ABORTED", False, "RECOGNITION_ERROR"), False)])
def test_every_end_turns_the_relay_off(make, tmp_path, result, expected, moved):
    bench = make()
    set_mode(tmp_path, json.dumps({**json.loads(result), "moved": moved}))
    assert bench.stand().answer() == expected
    no_relay_left(tmp_path)


def test_a_cancel_stops_the_arm(make, tmp_path):
    bench = make(move_s=5.0)
    assert processes(tmp_path, "relay") == [], "off until a goal comes"
    goal = bench.standing()
    assert len(processes(tmp_path, "relay")) == 1
    pressed = time.monotonic()
    goal.cancel()
    assert goal.answer() == ("CANCELED", False, "CANCELED")
    assert bench.arm()[-1]["cmd"] == "stop" and bench.arm()[-1]["t"] - pressed < 0.5
    assert json.loads((tmp_path / "stopped_by").read_text()) == {"stop": True}
    assert hold(tmp_path).exists(), "the arm is still at the box"
    no_relay_left(tmp_path)


def test_one_at_a_time_and_a_finished_request_is_not_run_again(make, tmp_path):
    bench = make(move_s=5.0)
    first = bench.standing()
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")
    first.cancel()
    first.answer()
    set_mode(tmp_path, '{"success": true, "reason": "", "moved": false}')
    request_id = str(uuid.uuid4())
    before = runs(tmp_path)
    for _ in range(2):
        assert bench.stand(request_id).answer() == ("SUCCEEDED", True, "")
    assert runs(tmp_path) == before + 1


# ---- HOME 복귀 (return_home)
def test_home_clears_the_mark(make, tmp_path):
    bench = make(return_home=True)
    set_mode(tmp_path, '"home"')
    for _ in range(2):                                  # 사람 손 없이 이어서 된다
        assert bench.stand().answer() == ("SUCCEEDED", True, "")
        assert not hold(tmp_path).exists() and bench.arm("move")[-1]["value"] == [0] * 6
        no_relay_left(tmp_path)


def test_without_home_the_next_stand_is_refused(make, tmp_path):
    bench = make(move_s=5.0, return_home=True)
    goal = bench.standing()
    goal.cancel()
    assert goal.answer()[2] == "CANCELED"
    assert hold(tmp_path).exists()
    before = runs(tmp_path)
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert runs(tmp_path) == before


# ---- 시작 검사: Phony가 내는 팔 상태
@pytest.mark.parametrize("values, reason", [
    ({"state": "ERROR"}, "NOT_READY"), ({"state": "TAKING_FULL"}, "NOT_READY"),
    ({"mode": "UNKNOWN"}, "MODE_MISMATCH"), ({"lock": False}, "LOCK_RELEASED")])
def test_the_arm_must_be_free(make, tmp_path, values, reason):
    bench = make()
    bench.says(**values)
    request_id = str(uuid.uuid4())
    assert bench.stand(request_id).answer() == ("ABORTED", False, reason)
    assert bench.arm() == [] and runs(tmp_path) == 0
    bench.says(state="IDLE", mode="TEST", lock=True)
    set_mode(tmp_path, '{"success": true, "reason": "", "moved": false}')
    assert bench.stand(request_id).answer()[0] == "SUCCEEDED", "a refused request may be sent again"


def test_an_unknown_arm_state_is_not_ready(make, tmp_path):
    bench = make(phony_state=False)
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert bench.arm() == []


def test_a_state_that_stopped_coming_is_not_ready(make):
    bench = make()
    bench.arm_state = None
    time.sleep(stand_node.STATE_FRESH_S + 0.3)
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")


def test_releasing_the_lock_stops_the_arm(make, tmp_path):
    bench = make(move_s=5.0)
    goal = bench.standing()
    bench.says(lock=False)
    assert goal.answer() == ("ABORTED", False, "LOCK_RELEASED")
    assert bench.arm()[-1]["cmd"] == "stop"


def test_the_real_arm_is_refused_by_default(make, tmp_path):
    setting = tmp_path / "safe.toml"
    setting.write_text(f'profile = "ep20s_b1"\nlog_dir = "{tmp_path}/log"\n')
    bench = make(config_file=str(setting))
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert bench.arm() == [] and processes(tmp_path, "ssh") == []


# ---- 중계를 켤 수 없을 때: 팔을 움직이지 않고 다시 할 수 있다
def refused(bench, folder):
    assert bench.stand().answer() == ("ABORTED", False, "NOT_READY")
    assert runs(folder) == 0 and bench.arm("move") == [] and not hold(folder).exists()
    no_relay_left(folder)


def test_a_pi_that_cannot_be_reached(make, tmp_path, monkeypatch):
    bench = make()
    monkeypatch.setenv("FAKE_SSH_DOWN", "1")
    refused(bench, tmp_path)


@pytest.mark.parametrize("held", ["lock", "port"])
def test_the_arm_is_in_use_elsewhere(make, tmp_path, held):
    """다른 프로그램이 잠금을 쥐었거나, 잠금을 모르는 프로그램이 팔 포트를 열고 있다."""
    bench = make()
    lock_file = tmp_path / ("arm.lock" if held == "lock" else "other.lock")
    other = subprocess.Popen([sys.executable, "-u", "-c",
                              "import fcntl, sys, time; a = open(sys.argv[1], 'a'); b = open(sys.argv[2], 'a'); "
                              "fcntl.flock(a, fcntl.LOCK_EX); print('held'); time.sleep(60)",
                              str(lock_file), str(tmp_path / ("x" if held == "lock" else "arm_port"))],
                             stdout=subprocess.PIPE, text=True)
    try:
        assert other.stdout.readline() == "held\n"
        refused(bench, tmp_path)
        assert bench.arm() == [], "not even connected"
    finally:
        other.kill()
        other.wait()
    set_mode(tmp_path, '{"success": true, "reason": "", "moved": false}')
    assert bench.stand().answer()[0] == "SUCCEEDED"


def test_the_port_is_taken_by_another_program(make, tmp_path):
    with socket.create_server(("127.0.0.1", 0)) as server:
        refused(make(relay_port=server.getsockname()[1]), tmp_path)


def test_something_else_answers_at_the_end_of_the_tunnel(make, tmp_path, monkeypatch):
    class Wrong(relay.Relay):
        def _check(self):
            self.session = "other"
            return super()._check()

    monkeypatch.setattr(stand_node, "Relay", Wrong)
    refused(make(), tmp_path)


def test_an_arm_that_already_moves_is_not_taken_over(make, tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_ARM_STARTS_MOVING_S", "3")
    refused(make(), tmp_path)


def test_a_cancel_while_the_relay_starts(make, tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_ARM_CONNECT_S", "2")
    bench = make()
    goal = bench.stand()
    wait_until(lambda: processes(tmp_path, "relay"), what="relay starting")
    goal.cancel()
    assert goal.answer() == ("CANCELED", False, "CANCELED")
    assert runs(tmp_path) == 0 and bench.arm("move") == []
    no_relay_left(tmp_path)


def test_no_move_without_the_mark(make, tmp_path):
    """팔이 홈을 떠난다는 표시를 남길 수 없으면 움직이지 않는다."""
    bench = make()
    hold(tmp_path).mkdir()
    assert bench.stand().answer()[0] == "ABORTED"
    assert bench.arm("move") == []


# ---- 도중에 무언가 죽거나 끊김
@pytest.mark.parametrize("victim, confirmed", [("worker", True), ("relay", False), ("ssh", False)])
def test_a_killed_process(make, tmp_path, victim, confirmed):
    """세우기 프로세스가 죽으면 중계가 팔을 세우고 확인해 준다. 중계나 ssh가 죽으면 확인할 길이 없다."""
    bench = make(move_s=8.0)
    said = []
    bench.node.get_logger().error = said.append
    goal = bench.standing()
    for pid in processes(tmp_path, victim):
        os.kill(pid, signal.SIGKILL)
    assert goal.answer()[0] == "ABORTED"
    if victim != "relay":                       # 중계가 SIGKILL로 죽으면 팔을 세울 프로그램이 없다
        bench.arm_stops()
    assert any("다가가지 마세요" in x for x in said) is not confirmed
    assert hold(tmp_path).exists()
    no_relay_left(tmp_path)


def test_a_silent_network(make, tmp_path):
    """연결은 있는데 아무것도 오가지 않는다. 노드는 기다리지 않고 끝내고, Pi에서는 중계가 팔을 세운다."""
    bench = make(move_s=20.0)
    goal = bench.standing()
    for pid in processes(tmp_path, "ssh"):
        os.kill(pid, signal.SIGSTOP)
    assert goal.answer() == ("ABORTED", False, "ARM_FAULT")
    bench.arm_stops()
    no_relay_left(tmp_path)


def test_a_worker_that_ignores_the_stop(make, tmp_path, monkeypatch):
    monkeypatch.setattr(client, "STOP_GRACE_S", 1.0)
    bench = make(move_s=20.0)
    set_mode(tmp_path, '"deaf"')
    goal = bench.standing()
    goal.cancel()
    assert goal.answer() == ("CANCELED", False, "CANCELED")
    bench.arm_stops()
    no_relay_left(tmp_path)


def test_closing_the_node_while_standing(make, tmp_path):
    bench = make(move_s=20.0)
    bench.standing()
    bench.node.closing = True                           # main()이 끝날 때 하는 일
    bench.arm_stops()
    no_relay_left(tmp_path, 5)


KILLED_WHILE_STANDING = """
import sys
from pathlib import Path
from stand_bench import StandBench
bench = StandBench(Path(sys.argv[1]), relay_idle_s=3.0)
goal = bench.standing()
print("standing", flush=True)
bench.thread.join()
"""


def test_a_killed_node_leaves_a_stopped_arm(tmp_path, monkeypatch):
    setup_environment(tmp_path, monkeypatch, 20.0)
    node = subprocess.Popen(
        [sys.executable, "-c", KILLED_WHILE_STANDING, str(tmp_path)], stdout=subprocess.PIPE, text=True,
        env={**os.environ, "PYTHONPATH": f"{HERE}:{os.environ['PYTHONPATH']}"})
    while "standing" not in (line := node.stdout.readline()):
        assert line
    node.kill()
    node.wait()
    wait_until(lambda: '"stop"' in (tmp_path / "arm.jsonl").read_text(), 3, "arm stopped")
    no_relay_left(tmp_path, 8)                   # 켠 노드가 없어졌으므로 중계가 스스로 끝난다
    assert processes(tmp_path, "worker") == []
    assert hold(tmp_path).exists(), "swaps stay blocked until a person checks"


@pytest.mark.parametrize("number", [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_the_relay_ends_cleanly_with_the_arm_library_loaded(tmp_path, monkeypatch, number):
    """움직이는 중에 어느 종료 신호가 와도 팔을 세우고 알린다. 팔 라이브러리가 먼저 만든 스레드가 있어도 같다."""
    setup_environment(tmp_path, monkeypatch, 20.0)
    by_hand = subprocess.Popen([sys.executable, "-u", str(RELAY), "--port", "0", "--serial",
                                str(tmp_path / "arm_port"), "--lock-file", str(tmp_path / "arm.lock")],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    port = int(re.search(r":(\d+) ", by_hand.stdout.readline()).group(1))
    robot = Robot("127.0.0.1", port)
    robot.call("move_to", angles=[90, 0, 0, 0, 0, 0], speed=20)
    by_hand.send_signal(number)
    assert "[RELAY_CLOSED] still=True" in by_hand.stdout.read()
    assert by_hand.wait() == 0
    assert '"stop"' in (tmp_path / "arm.jsonl").read_text()


# ---- 진짜 세우기 프로세스: STAND_BOX_PYTHON에 전용 가상환경의 python을 줄 때만
@pytest.fixture
def real_worker(tmp_path):
    """저장한 상자 자세는 실물 중계와 함께 쓸 수 없으므로(세우기 프로세스가 거절) 가짜 로봇 중계로 돌린다."""
    python = os.environ.get("STAND_BOX_PYTHON")
    if not python:
        pytest.skip("set STAND_BOX_PYTHON to the stand_box venv python")
    write_files(tmp_path)
    profile = (PACKAGE / "profiles" / "ep20s_b1.toml").read_text()
    for old, new in (("steps = 20", "steps = 2"), ("hold_s = 3.0", "hold_s = 0.3")):
        assert old in profile
        profile = profile.replace(old, new)
    (tmp_path / "short.toml").write_text(profile)
    (tmp_path / "dry.toml").write_text(
        (tmp_path / "stand.toml").read_text().replace('"ep20s_b1"', f'"{tmp_path}/short.toml"')
        .replace("allow_real = true", "allow_real = false"))
    return {"worker_python": python, "dry_run": True, "config_file": str(tmp_path / "dry.toml")}


def test_a_whole_run_with_the_real_worker(make, tmp_path, real_worker):
    """상자가 누워 있는 자세만 주므로 서지 않았다고 끝나는 것이 맞다."""
    bench = make(**real_worker)
    goal = bench.stand()
    assert goal.answer() == ("ABORTED", False, "PICK_FAILED")
    assert goal.phases == ["DETECTING", "STANDING", "VERIFYING"]
    assert bench.arm() == [] and not hold(tmp_path).exists(), "the dry-run relay never opens the arm"
    no_relay_left(tmp_path)


def test_a_cancel_with_the_real_worker(make, tmp_path, real_worker):
    bench = make(**real_worker)
    said = []
    bench.node.get_logger().info = said.append
    goal = bench.standing()
    goal.cancel()
    assert goal.answer() == ("CANCELED", False, "CANCELED")
    assert any("'stop_confirmed': True" in x for x in said)
    assert any("[RELAY_CLOSED] still=True" in x for x in said)
    no_relay_left(tmp_path)
