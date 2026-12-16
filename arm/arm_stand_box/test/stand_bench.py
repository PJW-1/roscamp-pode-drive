"""상자 세우기 노드를 가짜 ssh · 가짜 로봇팔과 함께 띄우는 시험대. 실물 Pi에는 접속하지 않는다."""
import json
import os
import socket
import sys
import threading
import time
import uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from arm_stand_box import node as stand_node
from fleet_interfaces.action import StandBox
from fleet_interfaces.msg import ArmState
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

HERE = Path(__file__).resolve().parent
DOMAIN = 95                                # 실물 망(6)과 다른 시험이 쓰지 않는 번호. phony 시험(96)과도 나눔
STATUS = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_CANCELED: "CANCELED",
          GoalStatus.STATUS_ABORTED: "ABORTED"}
# 노드가 켠 중계에 실제로 붙는다. mode 파일의 내용대로:
#   home = 움직인 뒤 HOME으로 돌아와 확인하고 성공(진짜 프로세스가 --return-home에서 하는 순서)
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
elif mode == "home":
    assert "--return-home" in sys.argv
    for target in (60, 0):
        robot.call("move_to", angles=[target, 0, 0, 0, 0, 0], speed=20)
        while robot.call("is_moving")["moving"]:
            time.sleep(0.02)
    say(event="result", success=True, reason="", code="stood", steps=20, moved=True, stopped=False,
        stop_sent=False, stop_confirmed=None, home=robot.call("confirm_home", tolerance_deg=5.0)["home"])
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


def setup_environment(folder, monkeypatch, move_s):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    monkeypatch.setenv("PATH", f"{HERE / 'fake_pi/bin'}:{os.environ['PATH']}")
    monkeypatch.setenv("PYTHONPATH", f"{HERE / 'fake_pi'}:{os.environ.get('PYTHONPATH', '')}")
    monkeypatch.setenv("FAKE_ARM_LOG", str(folder / "arm.jsonl"))
    monkeypatch.setenv("FAKE_ARM_MOVE_S", str(move_s))


def write_files(folder, mode='"run"'):
    """→ 노드 설정. allow_real은 켜지만 ssh와 팔이 모두 가짜라 실물로 가지 않는다."""
    script = folder / "worker"
    script.write_text(STAND_IN.format(python=sys.executable, folder=str(folder)))
    script.chmod(0o755)
    set_mode(folder, mode)
    (folder / "box.json").write_text('[{"pos_m": [0.2732, -0.05, 0.03], "quat_wxyz": [1, 0, 0, 0]}]')
    (folder / "stand.toml").write_text(CONFIG.format(folder=folder))
    return {"robot_host": "nobody@fake-pi", "robot_port": str(folder / "arm_port"),
            "arm_lock_file": str(folder / "arm.lock"), "worker_python": str(script),
            "config_file": str(folder / "stand.toml"), "relay_python": sys.executable,
            "relay_port": free_port(), "relay_idle_s": 10.0}


def wait_until(condition, timeout_s=15.0, what="condition"):
    deadline = time.monotonic() + timeout_s
    while not condition():
        assert time.monotonic() < deadline, f"{what}: not met in {timeout_s} s"
        time.sleep(0.01)


def wait(future, timeout_s=30.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    assert done.wait(timeout_s), "no answer"
    return future.result()


class Goal:
    def __init__(self, handle, phases):
        self.handle, self.phases = handle, phases
        self._future = handle.get_result_async()

    def answer(self):
        done = wait(self._future)
        return STATUS[done.status], done.result.success, done.result.reason

    def cancel(self):
        wait(self.handle.cancel_goal_async())


class StandBench:
    """세우기 노드 하나와 fleet 자리(액션 클라이언트). phony_state=True면 Phony 자리에서 팔 상태를 5 Hz로 낸다."""

    def __init__(self, folder, phony_state=True, domain=DOMAIN, **parameters):
        self.folder = folder
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        overrides = [Parameter(k, value=v) for k, v in {**write_files(folder), **parameters}.items()]
        original = stand_node.Node.__init__
        stand_node.Node.__init__ = lambda node, name: original(
            node, name, context=self.context, parameter_overrides=overrides)
        try:
            self.node = stand_node.StandBoxNode()
        finally:
            stand_node.Node.__init__ = original
        self.user = rclpy.create_node("fleet_stand_in", context=self.context)
        self.client = ActionClient(self.user, StandBox, "/arm_ship/stand_box")
        self.arm_state = {"state": "IDLE", "mode": "TEST", "lock": True}
        if phony_state:
            publisher = self.user.create_publisher(ArmState, "/arm_ship/state", qos_profile_sensor_data)
            self.user.create_timer(0.1, lambda: self.arm_state and publisher.publish(
                ArmState(arm_id="arm_ship", **self.arm_state)))
        self.executor = MultiThreadedExecutor(num_threads=8, context=self.context)
        self.executor.add_node(self.node)
        self.executor.add_node(self.user)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        assert self.client.wait_for_server(timeout_sec=10)
        if phony_state:
            wait_until(lambda: self.node.arm is not None, what="arm state")

    def says(self, **values):
        """Phony가 내는 상태를 바꾸고 노드가 받을 때까지 기다린다."""
        self.arm_state = {**self.arm_state, **values}
        wait_until(lambda: all(getattr(self.node.arm, k) == v for k, v in values.items()), what="arm state")

    def stand(self, request_id=None):
        phases = []
        goal = StandBox.Goal(request_id=request_id or str(uuid.uuid4()), order_id="T1")
        return Goal(wait(self.client.send_goal_async(
            goal, feedback_callback=lambda m: phases.append(m.feedback.phase))), phases)

    def standing(self):
        goal = self.stand()
        wait_until(lambda: "STANDING" in goal.phases, what="STANDING")
        return goal

    def arm(self, *names):
        """가짜 로봇팔이 받은 명령."""
        path = self.folder / "arm.jsonl"
        rows = [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
        return [r for r in rows if not names or r["cmd"] in names]

    def arm_stops(self, timeout_s=3.0):
        wait_until(lambda: self.arm()[-1]["cmd"] == "stop", timeout_s, "arm stopped")

    def close(self):
        self.node.closing = True
        self.executor.shutdown(timeout_sec=15)
        self.thread.join(timeout=10)
        self.client.destroy()
        self.node.server.destroy()
        self.node.destroy_node()
        self.user.destroy_node()
        rclpy.shutdown(context=self.context)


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


def no_relay_left(folder, timeout_s=0.5):
    wait_until(lambda: not processes(folder, "relay") and not processes(folder, "ssh"), timeout_s, "relay gone")


def hold(folder):
    return folder / "arm.lock.hold"


def runs(folder):
    path = Path(folder) / "runs"
    return len(path.read_text()) if path.exists() else 0
