"""교환과 세우기가 한 팔 · 한 비상정지를 함께 쓰는지. 세우기 프로세스 자리에는 작은 대역을 쓴다(torch 필요 없음)."""
import json
import os
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path

import pytest
from fleet_interfaces.action import StandBox
from fleet_interfaces.msg import ArmState
from phony_bench import HERE, Bench, setup_environment, wait_until
from rclpy.action import ActionClient

pytest.importorskip("arm_stand_box")
from arm_stand_box.settings import PACKAGE  # noqa: E402

RELAY = HERE.parents[1] / "arm_stand_box/pi/jetcobot_relay.py"
ESTOP, IDLE, ERROR = ArmState.STATE_ESTOP, ArmState.STATE_IDLE, ArmState.STATE_ERROR
# 노드가 켠 중계에 실제로 붙는다. mode 파일의 내용대로:
#   run = 팔을 움직여 놓고 정지 요청을 기다림, deaf = 움직여 놓고 정지 요청을 무시, 그 밖 = 바로 그 결과를 냄
STAND_IN = """#!{python}
import json, sys, time
from arm_stand_box.robot import Robot, RobotError
say = lambda **e: print(json.dumps(e), flush=True)
open({folder!r} + "/runs", "a").write("x")
host, port, session = sys.argv[sys.argv.index("--relay") + 1:][:3]
robot = Robot(host, int(port), 1.0)
assert robot.call("ping")["session"] == session
say(event="phase", phase="DETECTING")
mode = json.load(open({folder!r} + "/mode"))
if mode in ("run", "deaf"):
    robot.call("move_to", angles=[60, 0, 0, 0, 0, 0], speed=20)
    say(event="phase", phase="STANDING")
    import select
    try:
        while mode == "deaf" or not select.select([sys.stdin], [], [], 0.05)[0]:
            robot.call("get_angles")
        line = sys.stdin.readline()
        open({folder!r} + "/stopped_by", "w").write(line)
        say(event="result", success=False, reason="STOPPED", code="stop_requested", steps=1, moved=True,
            stopped=True, stop_sent=True, stop_confirmed=robot.stop())
    except RobotError as exc:
        say(event="result", success=False, reason="ARM_FAULT", code="robot_link", steps=1, moved=True,
            stopped=False, stop_sent=True, stop_confirmed=robot.stop())
else:
    say(event="result", code="x", steps=0, stopped=False, stop_sent=False, stop_confirmed=None, **mode)
"""
CONFIG = """
profile = "ep20s_b1"
log_dir = "{folder}/log"
[robot]
allow_real = true
[box]
source = "replay"
replay_file = "{folder}/box.json"
"""


def free_port():
    with socket.create_server(("127.0.0.1", 0)) as server:
        return server.getsockname()[1]


def set_mode(folder, text):
    (folder / "mode").write_text(text)


def write_files(folder, mode='"run"'):
    """→ 노드 설정. allow_real은 켜지만 ssh와 팔이 모두 가짜라 실물로 가지 않는다."""
    script = folder / "worker"
    script.write_text(STAND_IN.format(python=sys.executable, folder=str(folder)))
    script.chmod(0o755)
    set_mode(folder, mode)
    (folder / "box.json").write_text('[{"pos_m": [0.2732, -0.05, 0.03], "quat_wxyz": [1, 0, 0, 0]}]')
    (folder / "stand.toml").write_text(CONFIG.format(folder=folder))
    return {"stand_box_enabled": True, "stand_box_python": str(script),
            "stand_box_config": str(folder / "stand.toml"), "stand_box_relay_python": sys.executable,
            "stand_box_relay_port": free_port(), "stand_box_relay_idle_s": 10.0}


class StandBench(Bench):
    def __init__(self, *args, **parameters):
        super().__init__(*args, **parameters)
        self.stand_client = ActionClient(self.user, StandBox, "/arm_ship/stand_box")

    def stand(self, request_id=None):
        assert self.stand_client.wait_for_server(timeout_sec=10)
        return self.send(self.stand_client, StandBox.Goal(
            request_id=request_id or str(uuid.uuid4()), order_id="T1"))

    def close(self):
        self.stand_client.destroy()
        super().close()


@pytest.fixture
def make(tmp_path, monkeypatch):
    made = []

    def start(move_s=0.1, **parameters):
        setup_environment(tmp_path, monkeypatch, move_s)
        bench = StandBench(tmp_path, **{**write_files(tmp_path), **parameters})
        made.append(bench)
        bench.estop(False)
        bench.mode()
        return bench

    yield start
    for bench in made:
        bench.close()



def answer(goal):
    status, r = goal.result()
    return status, r.success, r.reason


def processes(folder, what):
    """what: "relay"(Pi에서 도는 중계) · "ssh"(그것을 띄운 가짜 ssh) · "worker"(세우기 프로세스)"""
    found = []
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            words = path.read_bytes().decode(errors="replace").split("\0")
        except OSError:
            continue
        text = " ".join(words)
        kind = ("worker" if str(folder / "worker") in words else
                "ssh" if any(w.endswith("fake_pi/bin/ssh") for w in words) else
                "relay" if len(words) > 2 and words[1] == "-u" else None)
        if kind == what and str(folder) in text and (kind == "worker" or "--idle-exit-s" in text):
            found.append(int(path.parent.name))
    return found


def standing(bench):
    goal = bench.stand()
    wait_until(lambda: "STANDING" in goal.phases, what="STANDING")
    return goal


def no_relay_left(folder, timeout_s=0.5):
    wait_until(lambda: not processes(folder, "relay") and not processes(folder, "ssh"), timeout_s, "relay gone")


def arm_log(folder):
    return [json.loads(line) for line in (folder / "arm.jsonl").read_text().splitlines()]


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
    assert json.loads((tmp_path / "stopped_by").read_text()) == {"stop": True}, "no reason is passed on"
    assert bench.state().state == ESTOP
    assert answer(bench.stand()) == ("ABORTED", False, "ESTOP")
    bench.estop(False)
    assert bench.state().state == ERROR
    no_relay_left(tmp_path)
    sent = bench.arm()
    time.sleep(0.5)
    assert runs(tmp_path) == 1 and bench.arm() == sent, "nothing starts again"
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
    assert len(bench.arm("connect")) == 1, "only the relay connected"
    stand.cancel()
    assert answer(stand) == ("CANCELED", False, "CANCELED")
    assert bench.lock(False)[0] and bench.lock(True)[0]
    swap = bench.swap()
    bench.wait_moves(2)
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
    assert bench.arm("move") == []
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


# ---- 중계를 켜고 끄기
def test_the_relay_is_on_only_while_standing(make, tmp_path):
    bench = make(move_s=3.0)
    assert processes(tmp_path, "relay") == [], "off until a goal comes"
    goal = standing(bench)
    assert len(processes(tmp_path, "relay")) == 1
    goal.cancel()
    assert answer(goal) == ("CANCELED", False, "CANCELED")
    assert bench.arm()[-1]["cmd"] == "stop"
    no_relay_left(tmp_path)


@pytest.mark.parametrize("result, expected, state", [
    ('{"success": true, "reason": "", "moved": true}', ("SUCCEEDED", True, ""), ERROR),
    ('{"success": false, "reason": "STAND_FAILED", "moved": true}', ("ABORTED", False, "PICK_FAILED"), ERROR),
    ('{"success": false, "reason": "RECOGNITION_ERROR", "moved": false}',
     ("ABORTED", False, "RECOGNITION_ERROR"), IDLE)])
def test_every_end_turns_the_relay_off(make, tmp_path, result, expected, state):
    bench = make()
    set_mode(tmp_path, result)
    assert answer(bench.stand()) == expected
    assert bench.state().state == state
    no_relay_left(tmp_path)
    if state == IDLE:                                   # 중계가 잠금을 놓았으므로 바로 교환할 수 있다
        assert bench.swap().result()[0] == "SUCCEEDED"


@pytest.mark.parametrize("why", ["estop", "mode", "lock", "real_not_allowed"])
def test_the_relay_is_not_started_when_the_job_may_not_run(make, tmp_path, why):
    files = write_files(tmp_path)
    if why == "real_not_allowed":
        config = tmp_path / "safe.toml"
        config.write_text((tmp_path / "stand.toml").read_text().replace("true", "false"))
        files["stand_box_config"] = str(config)
    bench = make(**files)
    if why == "estop":
        bench.estop(True)
    elif why == "lock":
        bench.lock(False)
    elif why == "mode":
        bench.node._admin.mode = "UNKNOWN"
    assert answer(bench.stand())[2] == {"estop": "ESTOP", "mode": "MODE_MISMATCH", "lock": "LOCK_RELEASED",
                                        "real_not_allowed": "NOT_READY"}[why]
    assert bench.arm() == [] and runs(tmp_path) == 0
    assert bench.state().state == (ESTOP if why == "estop" else IDLE)


def refused_and_ready_again(bench, folder):
    assert answer(bench.stand()) == ("ABORTED", False, "NOT_READY")
    assert runs(folder) == 0 and bench.arm("move") == []
    assert bench.state().state == IDLE
    no_relay_left(folder)


def test_a_pi_that_cannot_be_reached(make, tmp_path, monkeypatch):
    bench = make()
    monkeypatch.setenv("FAKE_SSH_DOWN", "1")
    refused_and_ready_again(bench, tmp_path)


def test_the_arm_is_in_use_elsewhere(make, tmp_path):
    """손으로 켠 중계가 이미 있다. 노드는 그 중계에 붙지도, 새로 켜지도 않는다."""
    bench = make()
    other = subprocess.Popen([sys.executable, "-u", str(RELAY), "--port", "0", "--serial",
                              str(tmp_path / "arm_port"), "--lock-file", str(tmp_path / "arm.lock")],
                             stdout=subprocess.PIPE, text=True)
    try:
        assert "relay listening" in other.stdout.readline()
        refused_and_ready_again(bench, tmp_path)
        assert bench.swap().result()[1].reason == "NOT_READY", "a swap stays away from it too"
        assert bench.arm("move") == []
    finally:
        other.send_signal(signal.SIGTERM)
        assert "still=True" in other.stdout.read()
        other.wait()
    assert bench.swap().result()[0] == "SUCCEEDED"


def test_the_port_is_taken_by_another_program(make, tmp_path):
    with socket.create_server(("127.0.0.1", 0)) as server:
        bench = make(stand_box_relay_port=server.getsockname()[1])
        refused_and_ready_again(bench, tmp_path)


def test_something_else_answers_at_the_end_of_the_tunnel(make, tmp_path):
    bench = make()
    from phony import relay, stand_box

    class Wrong(relay.Relay):
        def _check(self):
            self.session = "other"
            return super()._check()

    stand_box.Relay, original = Wrong, stand_box.Relay
    try:
        refused_and_ready_again(bench, tmp_path)
    finally:
        stand_box.Relay = original


def test_an_arm_that_already_moves_is_not_taken_over(make, tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_ARM_STARTS_MOVING_S", "3")
    bench = make()
    assert answer(bench.stand()) == ("ABORTED", False, "NOT_READY")
    assert runs(tmp_path) == 0


def test_a_stop_while_the_relay_starts(make, tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_ARM_CONNECT_S", "2")
    bench = make()
    goal = bench.stand()
    wait_until(lambda: processes(tmp_path, "relay"), what="relay starting")
    bench.estop(True)
    assert answer(goal) == ("ABORTED", False, "ESTOP")
    assert runs(tmp_path) == 0 and bench.arm("move") == []
    no_relay_left(tmp_path)


# ---- 도중에 무언가 죽거나 끊김: 팔이 서고, 확인하지 못하면 사람이 볼 때까지 막는다
def arm_stops(bench, timeout_s=3.0):
    wait_until(lambda: bench.arm()[-1]["cmd"] == "stop", timeout_s, "arm stopped")


def blocked_until_a_person_checks(bench):
    assert (bench.state().state, bench.state().detail) == (ERROR, "ARM_FAULT")
    assert answer(bench.stand())[2] == "NOT_READY"
    assert bench.swap().result()[1].reason == "NOT_READY"
    assert bench.lock(False)[0] and bench.lock(True)[0]
    assert bench.state().state == IDLE


@pytest.mark.parametrize("victim, confirmed", [("worker", True), ("relay", False), ("ssh", False)])
def test_a_killed_process(make, tmp_path, victim, confirmed):
    """세우기 프로세스가 죽으면 중계가 팔을 세우고 확인해 준다. 중계나 ssh가 죽으면 확인할 길이 없다."""
    bench = make(move_s=8.0)
    said = []
    bench.node.get_logger().warning = said.append
    goal = standing(bench)
    for pid in processes(tmp_path, victim):
        os.kill(pid, signal.SIGKILL)
    assert answer(goal) == ("ABORTED", False, "ARM_FAULT")
    if victim != "relay":                       # 중계가 SIGKILL로 죽으면 팔을 세울 프로그램이 없다
        arm_stops(bench)
    assert any("다가가지 마세요" in x for x in said) is not confirmed
    no_relay_left(tmp_path)
    blocked_until_a_person_checks(bench)


def test_a_silent_network(make, tmp_path):
    """연결은 있는데 아무것도 오가지 않는다. 노드는 기다리지 않고 끝내고, Pi에서는 중계가 팔을 세운다."""
    bench = make(move_s=20.0)
    goal = standing(bench)
    for pid in processes(tmp_path, "ssh"):
        os.kill(pid, signal.SIGSTOP)
    assert answer(goal) == ("ABORTED", False, "ARM_FAULT")
    arm_stops(bench)
    no_relay_left(tmp_path)
    blocked_until_a_person_checks(bench)


def test_a_worker_that_ignores_the_stop(make, tmp_path, monkeypatch):
    from arm_stand_box import client
    monkeypatch.setattr(client, "STOP_GRACE_S", 1.0)
    bench = make(move_s=20.0)
    set_mode(tmp_path, '"deaf"')
    goal = standing(bench)
    bench.estop(True)
    assert answer(goal) == ("ABORTED", False, "ESTOP")
    arm_stops(bench)
    no_relay_left(tmp_path)
    bench.estop(False)
    blocked_until_a_person_checks(bench)


def test_closing_the_node_while_standing(tmp_path, monkeypatch):
    setup_environment(tmp_path, monkeypatch, 20.0)
    bench = StandBench(tmp_path, **write_files(tmp_path))
    bench.estop(False)
    bench.mode()
    standing(bench)
    bench.node._alive = False                           # main()이 끝날 때 하는 일
    arm_stops(bench)
    no_relay_left(tmp_path, 5)
    bench.close()
    assert (tmp_path / "unfinished").exists(), "the arm is still at the box"


KILLED_WHILE_STANDING = """
import json, sys
from pathlib import Path
from test_node_stand_box import StandBench, standing
bench = StandBench(Path(sys.argv[1]), **json.loads(sys.argv[2]))
bench.estop(False)
bench.mode()
goal = standing(bench)
print("standing", flush=True)
bench.thread.join()
"""


def test_a_killed_node_leaves_a_stopped_arm_and_starts_again_in_error(make, tmp_path, monkeypatch):
    setup_environment(tmp_path, monkeypatch, 20.0)
    files = {**write_files(tmp_path), "stand_box_relay_idle_s": 3.0}
    node = subprocess.Popen(
        [sys.executable, "-c", KILLED_WHILE_STANDING, str(tmp_path), json.dumps(files)],
        stdout=subprocess.PIPE, text=True,
        env={**os.environ, "PYTHONPATH": f"{HERE}:{os.environ['PYTHONPATH']}"})
    while "standing" not in (line := node.stdout.readline()):
        assert line
    node.kill()
    node.wait()
    wait_until(lambda: any(r["cmd"] == "stop" for r in arm_log(tmp_path)), 3, "arm stopped")
    no_relay_left(tmp_path, 8)                   # 켠 노드가 없어졌으므로 중계가 스스로 끝난다
    assert processes(tmp_path, "worker") == []
    bench = make()
    blocked_until_a_person_checks(bench)
    assert bench.swap().result()[0] == "SUCCEEDED"


# ---- 진짜 세우기 프로세스: STAND_BOX_PYTHON에 전용 가상환경의 python을 줄 때만
@pytest.fixture
def real_worker():
    python = os.environ.get("STAND_BOX_PYTHON")
    if not python:
        pytest.skip("set STAND_BOX_PYTHON to the stand_box venv python")
    return python


def dry_run(files, folder, python, profile="ep20s_b1"):
    """저장한 상자 자세는 실물 중계와 함께 쓸 수 없으므로(세우기 프로세스가 거절) 가짜 로봇 중계로 바꾼다."""
    config = (folder / "stand.toml").read_text()
    (folder / "dry.toml").write_text(config.replace('"ep20s_b1"', f'"{profile}"')
                                     .replace("allow_real = true", "allow_real = false"))
    return {**files, "stand_box_python": python, "stand_box_dry_run": True,
            "stand_box_config": str(folder / "dry.toml")}


def test_a_stop_with_the_real_worker(make, tmp_path, real_worker):
    bench = make(**dry_run(write_files(tmp_path), tmp_path, real_worker))
    said = []
    bench.node.get_logger().info = bench.node._stand_box._log.info = said.append
    goal = bench.stand()
    wait_until(lambda: "STANDING" in goal.phases, 60)
    time.sleep(0.3)
    pressed = time.monotonic()
    bench.estop(True)
    assert answer(goal) == ("ABORTED", False, "ESTOP")
    print("stop to result", round(time.monotonic() - pressed, 3), "s")
    assert any("'stop_confirmed': True" in x for x in said)
    assert any("[RELAY_CLOSED] still=True" in x for x in said)
    no_relay_left(tmp_path)
    bench.estop(False)
    assert bench.state().state == ERROR


def test_a_whole_run_with_the_real_worker(make, tmp_path, real_worker):
    """가짜 로봇 중계(--dry-run)로 끝까지. 상자가 누워 있는 자세만 주므로 서지 않았다고 끝나는 것이 맞다."""
    profile = (PACKAGE / "profiles" / "ep20s_b1.toml").read_text()
    for old, new in (("steps = 20", "steps = 2"), ("hold_s = 3.0", "hold_s = 0.3")):
        assert old in profile
        profile = profile.replace(old, new)
    (tmp_path / "short.toml").write_text(profile)
    bench = make(**dry_run(write_files(tmp_path), tmp_path, real_worker, f"{tmp_path}/short.toml"))
    goal = bench.stand()
    assert answer(goal) == ("ABORTED", False, "PICK_FAILED")
    assert goal.phases == ["DETECTING", "STANDING", "VERIFYING"]
    assert bench.arm() == [], "the dry-run relay never opens the arm"
    assert bench.state().state == ERROR
    no_relay_left(tmp_path)
