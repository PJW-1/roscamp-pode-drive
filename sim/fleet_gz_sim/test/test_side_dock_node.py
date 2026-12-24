"""sim_stand_in이 출고 도킹 요청을 받아 로봇을 O_F에서 O까지 몰고 세우는지: 단륜 운동학으로 Gazebo를 대신한다."""
import math
import os
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fake_robots")
pytest.importorskip("nav_msgs.msg")

RATE = 2.0  # 시뮬 시각이 벽시계보다 빠른 배수


class Robot:
    """/pode1/cmd_vel을 적분해 /clock과 /pode1/sim/truth를 낸다."""

    def __init__(self, node, pose):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        self.pose, self.cmd, self.heard, self.t = list(pose), (0.0, 0.0), 0, 10.0
        self._odom, self._clock = Odometry, Clock
        self._truth = node.create_publisher(Odometry, "/pode1/sim/truth", 10)
        self._time = node.create_publisher(Clock, "/clock", 10)
        node.create_subscription(Twist, "/pode1/cmd_vel", self._on_cmd, 10)
        node.create_timer(0.01, self._tick)

    def _on_cmd(self, msg):
        self.cmd, self.heard = (msg.linear.x, msg.angular.z), self.heard + 1

    def _tick(self):
        dt = 0.01 * RATE
        self.t += dt
        v, w = self.cmd
        self.pose[0] += v * math.cos(self.pose[2]) * dt
        self.pose[1] += v * math.sin(self.pose[2]) * dt
        self.pose[2] += w * dt
        now = self._clock()
        now.clock.sec, now.clock.nanosec = int(self.t), int((self.t % 1.0) * 1e9)
        self._time.publish(now)
        odom = self._odom()
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.pose[:2]
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        self._truth.publish(odom)


@pytest.fixture
def world(tmp_path, request):
    from fleet_core.traffic.site import load_site
    from fleet_gz_sim.dock_stand_in import dock_stub_problems
    if dock_stub_problems(True, os.environ, workdir=tmp_path):
        pytest.skip("needs an isolated ROS domain")
    from fleet_gz_sim.stand_in_node import SimStandIn
    from fleet_interfaces.action import Dock
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from test_stand_in_battery import scenario_file
    request.addfinalizer(rclpy.try_shutdown)
    rclpy.init()
    site = load_site("v7")
    node = SimStandIn(parameter_overrides=[Parameter(k, value=v) for k, v in dict(
        use_sim_time=True, dock_stub=True, robots=["pode1"], map_file="v7", scenario_file=scenario_file(tmp_path, [])).items()])
    probe = rclpy.create_node("dock_probe")
    client = ActionClient(probe, Dock, "/pode1/dock")
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def dock(pose, dock_id):
        robot = Robot(probe, pose)
        assert client.wait_for_server(5.0)
        time.sleep(0.5)
        steps = []
        sent = client.send_goal_async(Dock.Goal(dock_id=dock_id), feedback_callback=lambda m: steps.append(m.feedback.phase))
        _until(sent.done, 5.0)
        got = sent.result().get_result_async()
        _until(got.done, 25.0)
        time.sleep(0.3)
        return robot, got.result().result, steps
    yield site, dock
    executor.shutdown()
    thread.join(2.0)
    node.destroy_node()
    probe.destroy_node()


def _until(ready, limit_s):
    end = time.monotonic() + limit_s
    while not ready():
        assert time.monotonic() < end, "no answer in time"
        time.sleep(0.02)


def _front(site, node):
    return (*site.node_pose(site.fronts[node].node), site.fronts[node].yaw)


def test_the_outbound_dock_drives_the_robot_onto_the_dock_and_stops(world):
    site, dock = world
    x, y, yaw = _front(site, "O")
    robot, result, steps = dock((x + 0.061, y - 0.025, yaw), "OUTBOUND")  # 12-24 주문 판에서 실패한 자세
    assert result.success and math.hypot(result.error_x_cm, result.error_y_cm) < 2.0
    assert math.dist(robot.pose[:2], site.node_pose("O")) < 0.02
    assert abs(math.remainder(robot.pose[2] - math.pi, math.tau)) < math.radians(5.0)
    assert robot.cmd == (0.0, 0.0) and steps == ["APPROACH", "ALIGN", "DONE"]


def test_a_hidden_marker_fails_without_moving(world):
    site, dock = world
    x, y, yaw = _front(site, "O")
    robot, result, _steps = dock((x, y, yaw + math.radians(60.0)), "OUTBOUND")
    assert not result.success and robot.pose[:2] == [x, y]


def test_a_robot_already_on_the_dock_is_only_measured(world):
    """앞 자리를 끈 관제는 도크 자리까지 직접 몰고 온다."""
    site, dock = world
    x, y = site.node_pose("O")
    robot, result, _steps = dock((x + 0.02, y, math.pi), "OUTBOUND")
    assert result.success and robot.heard == 0
