"""관문 노드를 Gazebo 없이 진짜 ROS로: 방식마다 cmd_vel_gated에 나가는 명령. ROS가 없으면 건너뛴다.

    PILOT_PYTHON=<torch가 있는 파이썬> PILOT_POLICY=<체크포인트, 없으면 policy 방식은 안 봄> ROS_DOMAIN_ID=75 python3 -m pytest -q tools/person_pilot/test_gate_ros.py
"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("pode_fsm")
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from nav_msgs.msg import Path as NavPath  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

HERE = Path(__file__).resolve().parent
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AT, ODOM0 = (0.50, 0.55), (0.2, -0.1)  # map의 로봇 자리, odom의 로봇 자리
PERSON = (0.95, 0.55)  # map의 사람 (로봇 앞 0.45 m, 길 위)


def ranges(person):
    """라이다 640줄(x −0.017): 통로 벽 y 0.754 · 0.404와 사람."""
    out, ox, oy = [], AT[0] - 0.017, AT[1]
    for i in range(640):
        a = -math.pi + 2 * math.pi * i / 640
        c, s = math.cos(a), math.sin(a)
        r = min((0.754 - oy) / s if s > 1e-6 else 9.0, (0.404 - oy) / s if s < -1e-6 else 9.0, 3.0)
        if person:
            dx, dy = PERSON[0] - ox, PERSON[1] - oy
            along, off = dx * c + dy * s, abs(dx * s - dy * c)
            if along > 0 and off < 0.04:
                r = min(r, along - math.sqrt(0.04**2 - off**2))
        out.append(float(r))
    return out


class Fake:
    def __init__(self):
        self.n = rclpy.create_node("fake_robot", namespace="pode1")
        pub = self.n.create_publisher
        self.odom, self.scan = pub(Odometry, "odom", qos_profile_sensor_data), pub(LaserScan, "scan", qos_profile_sensor_data)
        self.tf, self.tfs = pub(TFMessage, "tf", 10), pub(TFMessage, "tf_static", LATCHED)
        self.nav, self.det = pub(Twist, "cmd_vel", 10), pub(Detection3DArray, "vision/detections", 5)
        self.arm, self.path = pub(String, "person_pilot/arm", LATCHED), pub(NavPath, "person_pilot/path", LATCHED)
        self.sent, self.logs, self.clouds, self.person = [], [], [], False
        self.n.create_subscription(Twist, "cmd_vel_gated", lambda m: self.sent.append((m.linear.x, m.angular.z)), 10)
        self.n.create_subscription(String, "person_pilot/log", lambda m: self.logs.append(json.loads(m.data)), 50)
        self.n.create_subscription(PointCloud2, "vision_obstacles", self.clouds.append, 5)
        lidar = self.link("base_footprint", "laser", -0.017, 0.0)
        self.tfs.publish(TFMessage(transforms=[lidar]))
        self.k = 0
        self.n.create_timer(0.05, self.tick)

    def link(self, a, b, x, y):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.n.get_clock().now().to_msg(), a, b
        t.transform.translation.x, t.transform.translation.y, t.transform.rotation.w = float(x), float(y), 1.0
        return t

    def tick(self):
        now = self.n.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.orientation.w = *ODOM0, 1.0
        self.odom.publish(o)
        self.tf.publish(TFMessage(transforms=[self.link("map", "odom", AT[0] - ODOM0[0], AT[1] - ODOM0[1]), self.link("odom", "base_footprint", *ODOM0)]))
        nav = Twist()
        nav.linear.x = 0.11
        self.nav.publish(nav)
        self.k += 1
        if self.k % 2 == 0:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, "laser"
            s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, 2 * math.pi / 640
            s.range_min, s.range_max, s.ranges = 0.05, 8.0, ranges(self.person)
            self.scan.publish(s)
            d = Detection3DArray()
            d.header.stamp, d.header.frame_id = now, "base_footprint"
            if self.person:
                one, h = Detection3D(header=d.header), ObjectHypothesisWithPose()
                h.hypothesis.class_id, h.hypothesis.score = "person", 1.0
                one.results.append(h)
                one.bbox.center.position.x, one.bbox.center.position.y = PERSON[0] - AT[0] - 0.04, 0.0
                d.detections.append(one)
            self.det.publish(d)

    def go(self, arm):
        self.arm.publish(String(data=arm))
        p = NavPath()
        p.header.frame_id = "map"
        for k in range(45):
            q = PoseStamped()
            q.pose.position.x, q.pose.position.y, q.pose.orientation.w = 0.5 + 0.025 * k, 0.55, 1.0
            p.poses.append(q)
        self.path.publish(p)

    def spin(self, seconds):
        self.sent.clear(), self.logs.clear(), self.clouds.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.n, timeout_sec=0.05)


@pytest.fixture(scope="module")
def robot():
    rclpy.init()
    f = Fake()
    cmd = [sys.executable, str(HERE / "gate_node.py"), "--ros-args", "-r", "__ns:=/pode1", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static", "-p", f"policy:={os.environ.get('PILOT_POLICY', '')}"]
    p = subprocess.Popen(cmd, env=dict(os.environ))
    end = time.monotonic() + 40
    while not f.logs and time.monotonic() < end and p.poll() is None:
        rclpy.spin_once(f.n, timeout_sec=0.1)
    assert f.logs, "the gate node did not start"
    yield f
    p.terminate()
    p.wait(10)
    f.n.destroy_node()
    rclpy.try_shutdown()


def test_every_arm_sends_what_it_should(robot):
    f = robot
    f.spin(0.5)
    assert set(f.sent) == {(0.0, 0.0)}  # 방식을 고르기 전에는 서 있다
    for arm in ("nav", "stop3", "table", "predict"):
        f.person = False
        f.go(arm)
        f.spin(1.0)
        f.spin(0.5)
        assert f.sent and min(v for v, _ in f.sent) > 0.10, (arm, f.sent[-3:])
        assert 7 <= len(f.sent) <= 13, (arm, len(f.sent))  # 20 Hz
        f.person = True
        f.spin(1.0)
        f.spin(0.5)
        row = f.logs[-1]
        assert row["person"] is not None and math.dist(row["person"][:2], PERSON) < 0.04, (arm, row)
        if arm in ("nav", "predict"):
            assert f.sent[-1][0] == pytest.approx(0.11)
        else:
            assert f.sent[-1] == (0.0, 0.0), (arm, f.sent[-3:])
        assert bool(f.clouds) == (arm == "predict")
        if f.clouds:
            assert f.clouds[-1].header.frame_id == "base_footprint" and f.clouds[-1].width > 50
        f.arm.publish(String(data="hold"))
        f.person = False
        f.path.publish(NavPath())
        f.spin(0.5)
        f.spin(0.3)
        assert set(f.sent) == {(0.0, 0.0)}


@pytest.mark.skipif(not os.environ.get("PILOT_POLICY"), reason="no checkpoint given")
def test_the_policy_drives_within_its_limits(robot):
    f = robot
    f.person = False
    f.go("policy")
    f.spin(1.0)
    f.spin(1.0)
    assert 15 <= len(f.sent) <= 25 and all(-0.051 <= v <= 0.121 and abs(w) <= 1.001 for v, w in f.sent)
    assert any(abs(v) + abs(w) > 0.01 for v, w in f.sent) and "pv" in f.logs[-1]
