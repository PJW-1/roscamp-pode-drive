"""도킹 받아들이기 도구 dock_check 시험. 판정은 ROS 없이, 서버와의 만남은 격리 도메인에서."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "tools" / "real_pode"
sys.path.insert(0, str(KIT))

import dock_check as dc  # noqa: E402

TEST_DOMAIN = os.environ.get("DOCK_CHECK_TEST_DOMAIN", "65")


# ---- 판정(ROS 없음) ----
def test_one_server_passes_and_names_the_node():
    ok, line = dc.judge_servers(["/pode1/dock_server"])
    assert ok and line.startswith("PASS 서버:") and "/pode1/dock_server" in line


@pytest.mark.parametrize("nodes", [[], ["/a", "/b"]])
def test_zero_or_two_servers_fail(nodes):
    ok, line = dc.judge_servers(nodes)
    assert not ok and line.startswith("FAIL 서버:")


def test_phases_must_not_be_empty():
    assert dc.judge_phases(["APPROACH", "ALIGN"])[0]
    ok, line = dc.judge_phases([])
    assert not ok and line.startswith("FAIL 피드백:")
    assert "APPROACH -> ALIGN" in dc.judge_phases(["APPROACH", "ALIGN"])[1]


def test_result_success_passes():
    ok, line = dc.judge_result(dc.SUCCEEDED, True, 1.0, -2.0, 0.0)
    assert ok and line.startswith("PASS 결과:") and "error_x_cm=1.0" in line


@pytest.mark.parametrize("status,success", [(dc.ABORTED, False), (dc.SUCCEEDED, False),
                                            (dc.ABORTED, True)])
def test_result_failure_or_mismatch_fails(status, success):
    assert dc.judge_result(status, success, 0.0, 0.0, 0.0)[1].startswith("FAIL 결과:")


def test_quiet_needs_zero_messages():
    assert dc.judge_quiet(0, 5.0)[1].startswith("PASS 조용함:")
    ok, line = dc.judge_quiet(1, 5.0)
    assert not ok and line.startswith("FAIL 조용함:") and "1" in line


def test_cancel_accepted_canceled_and_false_passes():
    ok, line = dc.judge_cancel(dc.CANCEL_OK, dc.CANCELED, False)
    assert ok and line.startswith("PASS 취소:")


@pytest.mark.parametrize("code,status,success", [
    (dc.CANCEL_OK, dc.CANCELED, True),   # 취소 뒤 success=true
    (dc.CANCEL_OK, dc.SUCCEEDED, False),  # 취소를 받고도 성공으로 끝남
    (2, dc.SUCCEEDED, True),             # 취소 거절
])
def test_cancel_wrong_outcome_fails(code, status, success):
    assert dc.judge_cancel(code, status, success)[1].startswith("FAIL 취소:")


def test_exit_code_is_one_when_any_line_fails():
    assert dc.exit_code([(True, "PASS a"), (True, "PASS b")]) == 0
    assert dc.exit_code([(True, "PASS a"), (False, "FAIL b")]) == 1


# ---- ROS: 대역과 가짜 서버 ----
FAKE = '''
import sys, time, threading
import rclpy
from fleet_interfaces.action import Dock
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
robot, mode, name = sys.argv[1], sys.argv[2], sys.argv[3]
rclpy.init()
node = Node(name)
pub = node.create_publisher(Twist, f"/{robot}/cmd_vel", 10)
def run(handle):
    handle.publish_feedback(Dock.Feedback(phase="MOVE"))
    time.sleep(0.5)
    handle.succeed()
    if mode == "noisy":  # 결과를 보낸 뒤에 cmd_vel을 낸다
        for i in range(3):
            threading.Timer(0.5 * (i + 1), lambda: pub.publish(Twist())).start()
    return Dock.Result(success=True)
ActionServer(node, Dock, f"/{robot}/dock", execute_callback=run)
ex = MultiThreadedExecutor(); ex.add_node(node)
try:
    ex.spin()
except BaseException:
    pass
'''

STATE = '''
import sys
import rclpy
from fleet_core.common.contract import load_contract, to_ros_qos
from fleet_core.fleet_map import load_fleet_map
from fleet_interfaces.msg import RobotState
from ament_index_python.packages import get_package_share_directory
robot = sys.argv[1]
rclpy.init()
node = rclpy.create_node("dock_check_state")
c = load_contract(get_package_share_directory("fleet_interfaces") + "/contract.yaml")
pub = node.create_publisher(RobotState, c.name("robot_state", pode=robot), to_ros_qos(c.qos("robot_state")))
x, y = load_fleet_map("v7").node_pose("W")[:2]
def tick():
    m = RobotState(robot_id=robot, state="IDLE")
    m.pose.x, m.pose.y = float(x), float(y)
    pub.publish(m)
node.create_timer(0.1, tick)
try:
    rclpy.spin(node)
except BaseException:
    pass
'''


@pytest.fixture
def ros(tmp_path):
    pytest.importorskip("rclpy")
    pytest.importorskip("fleet_interfaces.action")
    env = dict(os.environ, ROS_DOMAIN_ID=TEST_DOMAIN, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               PYTHONUNBUFFERED="1")
    env.pop("ROS_DISCOVERY_SERVER", None)
    env.pop("ROS_STATIC_PEERS", None)
    procs = []

    def spawn(cmd):
        p = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)  # ros2 run의 자식까지 한 묶음으로 끝낸다
        procs.append(p)
        return p

    def script(name, text, *args):
        path = tmp_path / name
        path.write_text(text, encoding="utf-8")
        return spawn([sys.executable, str(path), *args])

    yield env, spawn, script
    for p in procs:
        os.killpg(p.pid, signal.SIGINT)
    for p in procs:
        try:
            p.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def run_tool(env, robot, *extra, timeout=90):
    p = subprocess.run([sys.executable, str(KIT / "dock_check.py"), "--robot", robot,
                        "--dock", "WORK", "--quiet-s", "2", *extra],
                       env=env, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def start_stand_in(env, spawn, script, robot):
    scenario = ROOT / "sim" / "fake_robots" / "scenarios" / "real_two_orders.yaml"
    spawn(["ros2", "run", "fake_robots", "real_dock_wait_node", "--ros-args",
           "-p", f"robots:={robot}", "-p", f"scenario_file:={scenario}",
           "-p", "map_file:=v7", "-p", "use_sim_time:=false",
           "-r", f"__node:=stand_in_{robot}"])  # 같은 이름의 노드가 겹치면 그래프 조회가 섞인다
    script("state.py", STATE, robot)
    time.sleep(3.0)


def test_stand_in_passes_every_item(ros):
    env, spawn, script = ros
    robot = f"t{os.getpid()}a"
    start_stand_in(env, spawn, script, robot)
    code, out = run_tool(env, robot)
    assert code == 0, out
    for item in ("서버", "피드백", "결과", "조용함"):
        assert f"PASS {item}:" in out, out
    assert "FAIL" not in out


def test_stand_in_cancel_passes(ros):
    env, spawn, script = ros
    robot = f"t{os.getpid()}b"
    start_stand_in(env, spawn, script, robot)
    code, out = run_tool(env, robot, "--cancel-after", "1")
    assert code == 0, out
    for item in ("서버", "취소", "조용함"):
        assert f"PASS {item}:" in out, out
    assert "FAIL" not in out


def test_cmd_vel_after_the_result_fails(ros):
    env, spawn, script = ros
    robot = f"t{os.getpid()}c"
    script("fake.py", FAKE, robot, "noisy", "noisy_dock")
    time.sleep(2.0)
    code, out = run_tool(env, robot)
    assert code == 1, out
    assert "FAIL 조용함:" in out and "PASS 서버:" in out, out


def test_two_servers_fail(ros):
    env, spawn, script = ros
    robot = f"t{os.getpid()}d"
    script("fake1.py", FAKE, robot, "quiet", "dock_one")
    script("fake2.py", FAKE, robot, "quiet", "dock_two")
    time.sleep(2.0)
    code, out = run_tool(env, robot)
    assert code == 1, out
    assert "FAIL 서버:" in out and "dock_one" in out and "dock_two" in out, out


def test_no_server_fails_and_ends(ros):
    env, _, _ = ros
    code, out = run_tool(env, f"t{os.getpid()}e", "--wait-s", "2")
    assert code == 1 and "FAIL 서버:" in out, out
