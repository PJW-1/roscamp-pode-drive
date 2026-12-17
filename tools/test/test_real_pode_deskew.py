"""SCAN_DESKEW=1의 노드: 바퀴 TF가 있으면 편 스캔을, 없으면 받은 스캔을 낸다. 빌드한 pode_scan_deskew가 있어야 한다(없으면 건너뜀)."""
import math
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("tf2_msgs.msg")
from ament_index_python.packages import PackageNotFoundError, get_package_prefix  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

try:
    EXE = get_package_prefix("pode_scan_deskew") + "/lib/pode_scan_deskew/scan_deskew"
except PackageNotFoundError:
    pytest.skip("pode_scan_deskew not installed", allow_module_level=True)

N, T0 = 720, 1000.0


def _tf(parent, child, t, x, yaw):
    m = TransformStamped()
    m.header.stamp, m.header.frame_id, m.child_frame_id = Time(nanoseconds=int(t * 1e9)).to_msg(), parent, child
    m.transform.translation.x = x
    m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return TFMessage(transforms=[m])


def _scan(t):
    # 한 빔만 1 m. 스캔 중간에 찍힌 빔이다
    m = LaserScan()
    m.header.stamp, m.header.frame_id = Time(nanoseconds=int(t * 1e9)).to_msg(), "rplidar_link"
    m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi, 2 * math.pi / (N - 1)
    m.time_increment, m.scan_time, m.range_min, m.range_max = 0.1 / (N - 1), 0.1, 0.05, 40.0
    m.ranges = [math.inf] * N
    m.ranges[N // 2] = 1.0
    return m


def test_flattens_with_wheel_tf_and_passes_the_scan_on_without_it(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "95")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    for name in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_STATIC_PEERS"):
        monkeypatch.delenv(name, raising=False)
    proc = subprocess.Popen([EXE, "--ros-args", "-r", "__ns:=/pode1"])
    rclpy.init()
    node, got = rclpy.create_node("feed"), []
    node.create_subscription(LaserScan, "/pode1/scan", got.append, 10)
    tf = node.create_publisher(TFMessage, "/pode1/tf", 100)
    fixed = node.create_publisher(TFMessage, "/pode1/tf_static",
                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    raw = node.create_publisher(LaserScan, "/pode1/scan_raw", 10)

    def until(done, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.02)
        return done()

    def hit(m):
        k = [i for i, r in enumerate(m.ranges) if math.isfinite(r)]
        assert len(k) == 1
        return k[0]
    try:
        assert until(lambda: raw.get_subscription_count() and tf.get_subscription_count()
                     and fixed.get_subscription_count() and node.count_publishers("/pode1/scan"), 20)
        fixed.publish(_tf("base_footprint", "rplidar_link", 0.0, 0.0, math.pi))
        until(lambda: False, 0.5)
        for k in range(-1, 3):  # 1 rad/s로 돈다. 마지막 빔보다 앞선 것까지만
            tf.publish(_tf("odom", "base_footprint", T0 + 0.033 * k, 0.0, 0.033 * k))
        until(lambda: False, 0.3)
        raw.publish(_scan(T0))
        assert not until(lambda: got, 0.5)  # 마지막 빔보다 늦은 TF를 기다린다
        tf.publish(_tf("odom", "base_footprint", T0 + 0.132, 0.0, 0.132))
        assert until(lambda: got, 2.0)
        # 0.05 s 뒤에 찍힌 빔은 0.05 rad(5.7칸)만큼 왼쪽으로 간다. 시각은 그대로다
        assert hit(got[0]) - N // 2 in (5, 6) and got[0].time_increment == 0.0
        assert got[0].header == _scan(T0).header
        got.clear()
        raw.publish(_scan(T0 + 5.0))  # 바퀴 TF가 끊겼다
        assert not until(lambda: got, 0.3)
        raw.publish(_scan(T0 + 5.1))
        assert until(lambda: got, 2.0)
        assert hit(got[0]) == N // 2 and got[0].time_increment > 0.0
        assert got[0].header == _scan(T0 + 5.0).header
    finally:
        proc.terminate()
        proc.wait(10)
        node.destroy_node()
        rclpy.shutdown()
