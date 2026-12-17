"""tools/real_pode/imu_check.sh 시험. 가짜 IMU 노드와 가짜 ros2로 본다(로봇 안 씀)."""
import fcntl
import os
import shutil
import subprocess
import time
from pathlib import Path

import pytest

KIT = Path(__file__).resolve().parents[2] / "tools" / "real_pode"

NODE = """#!/bin/bash
echo "$@" > "$FAKE_DIR/node.args"
echo $$ > "$FAKE_DIR/node.pid"
echo "Initialize IMU device [0xa0]"
[ "$NODE_MODE" = die ] && { echo "Failed to init I2C"; exit 1; }
[ "$NODE_MODE" = stubborn ] && trap "" TERM
while true; do sleep 0.05; done
"""
ROS2 = """#!/bin/bash
echo "$@" > "$FAKE_DIR/ros2.args"
env | grep "^ROS_" > "$FAKE_DIR/ros2.env"
sleep 0.5
if [ -n "$FAKE_RATE" ]; then
  echo "average rate: 11.000"; echo "	min: 0.01s max: 0.04s"; echo "average rate: $FAKE_RATE"
fi
"""


def _check(tmp_path, *args, installed=True, busy=False, **extra):
    kit = tmp_path / "kit"
    (kit / "logs").mkdir(parents=True)
    for name in ("imu_check.sh", "env.sh", "net.sh"):
        shutil.copy(KIT / name, kit)
    program = tmp_path / "prefix" / "lib" / "pinky_imu_bno055" / "main_node"
    fake = tmp_path / "bin" / "ros2"
    for path, text in ((program, NODE), (fake, ROS2)):
        path.parent.mkdir(parents=True)
        path.write_text(text)
        path.chmod(0o755)
    home = tmp_path / "home"
    for name in ("pinky_pro", "nav2fleet_ws"):
        (home / name / "install").mkdir(parents=True)
        (home / name / "install" / "local_setup.bash").write_text("")
    (tmp_path / "ros.bash").write_text("")
    env = {"PATH": f"{fake.parent}:/usr/bin:/bin", "HOME": str(home), "FAKE_DIR": str(tmp_path),
           "ROS_SETUP": str(tmp_path / "ros.bash"),
           "AMENT_PREFIX_PATH": str(tmp_path / "prefix") if installed else "/nonexistent", **extra}
    lock = open(kit / "logs" / "start.lock", "w")
    if busy:
        fcntl.flock(lock, fcntl.LOCK_EX)
    run = subprocess.run(["bash", str(kit / "imu_check.sh"), *(args or ("pode1", "1"))], env=env,
                         capture_output=True, text=True, timeout=60)
    lock.close()
    note = kit / "logs" / "imu_check.txt"
    return run, note.read_text().strip() if note.exists() else None


def _node_gone(tmp_path):
    pid = int((tmp_path / "node.pid").read_text())
    for _ in range(20):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.1)
    return False


@pytest.mark.parametrize("mode", ["", "stubborn"])
def test_a_publishing_imu_is_ok_and_the_node_is_stopped(tmp_path, mode):
    run, note = _check(tmp_path, FAKE_RATE="29.213", NODE_MODE=mode)
    assert run.returncode == 0, run.stdout + run.stderr
    assert note == "ok 29.213 Hz (/pode1/imu_raw)" and note in run.stdout
    assert "__ns:=/pode1" in (tmp_path / "node.args").read_text()
    assert _node_gone(tmp_path)
    # 디스커버리 서버 없이 로봇 안에서만 본다
    seen = (tmp_path / "ros2.env").read_text()
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" in seen and "ROS_DISCOVERY_SERVER" not in seen


@pytest.mark.parametrize("extra, installed, why", [
    ({}, False, "깔려 있지 않다"),
    ({}, True, "imu_raw가 6 s 동안 안 나옴"),
    ({"NODE_MODE": "die", "FAKE_RATE": "29.2"}, True, "노드가 점검 중에 끝남(Failed to init I2C)"),
])
def test_a_missing_or_silent_imu_is_noted_but_not_an_error(tmp_path, extra, installed, why):
    run, note = _check(tmp_path, installed=installed, **extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert note.startswith("no ") and why in note
    assert not installed or _node_gone(tmp_path)


def test_a_running_start_is_not_disturbed(tmp_path):
    run, note = _check(tmp_path, busy=True, FAKE_RATE="29.2")
    assert run.returncode == 1 and note is None and not (tmp_path / "node.pid").exists()


@pytest.mark.parametrize("args", [(), ("Pode 1",), ("pode1", "0"), ("pode1", "x"), ("a", "1", "2")])
def test_bad_arguments(tmp_path, args):
    run, note = _check(tmp_path, *(args or ("",)))
    assert run.returncode == 2 and note is None


def test_the_overlaid_node_is_used_like_in_the_launch(tmp_path):
    # 덧씌운 작업공간의 노드가 앞에 있다: launch가 띄울 그것을 점검한다
    top = tmp_path / "top" / "lib" / "pinky_imu_bno055" / "main_node"
    top.parent.mkdir(parents=True)
    top.write_text(NODE)
    top.chmod(0o755)
    run, note = _check(tmp_path, FAKE_RATE="29.2",
                       AMENT_PREFIX_PATH=f"{tmp_path / 'top'}:{tmp_path / 'prefix'}")
    assert run.returncode == 0 and note.startswith("ok 29.2"), run.stdout + run.stderr
    assert str(top) in run.stdout


@pytest.mark.parametrize("refused", [True, False])
def test_only_a_running_imu_node_blocks_the_check(tmp_path, refused):
    # 명령줄에 글자만 든 셸은 막지 않는다
    other = tmp_path / "else" / "lib" / "pinky_imu_bno055" / "main_node"
    other.parent.mkdir(parents=True)
    shutil.copy("/usr/bin/sleep", other)
    argv = [str(other), "30"] if refused else ["bash", "-c", "sleep 30; : " + str(other)]
    proc = subprocess.Popen(argv, start_new_session=True)
    try:
        time.sleep(0.2)
        run, note = _check(tmp_path, FAKE_RATE="29.2")
        assert (run.returncode == 1 and note is None) if refused else note.startswith("ok"), run.stdout
    finally:
        os.killpg(proc.pid, 9)
        proc.wait()
