"""EKF=1의 launch 연결: 가짜 바퀴 · IMU로 진짜 launch 조각을 띄워 odom과 TF를 누가 내는지 본다.

robot_localization과 빌드한 pode_gyro_fix가 있어야 한다(없으면 건너뜀).
"""
import math
import os
import signal
import stat
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("launch_ros")
from ament_index_python.packages import PackageNotFoundError, get_package_prefix  # noqa: E402

KIT = Path(__file__).resolve().parents[1] / "real_pode"
for need in ("robot_localization", "pode_gyro_fix"):
    try:
        get_package_prefix(need)
    except PackageNotFoundError:
        pytest.skip(f"{need} not installed", allow_module_level=True)

# 바퀴는 0.5 rad/s로 돈다고 하고, 자이로는 1.035 × 0.4 rad/s를 낸다(진짜 0.4). 2 s마다 튄 값 하나
WHEEL = """
import math, os, rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
rclpy.init(); n = Node("pinky_bringup"); pub = n.create_publisher(Odometry, "odom", 10)
tf = TransformBroadcaster(n); s = {"a": 0.0}
def tick():
    if os.path.exists(os.environ["WHEEL_STOP"]): return
    s["a"] += 0.5 / 30; t = n.get_clock().now().to_msg(); m = Odometry()
    m.header.stamp, m.header.frame_id, m.child_frame_id = t, "odom", "base_footprint"
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(s["a"] / 2), math.cos(s["a"] / 2)
    m.twist.twist.linear.x, m.twist.twist.angular.z = 0.1, 0.5
    pub.publish(m); g = TransformStamped(); g.header, g.child_frame_id = m.header, "base_footprint"
    g.transform.rotation = m.pose.pose.orientation; tf.sendTransform(g)
n.create_timer(1 / 30, tick); rclpy.spin(n)
"""
GYRO = """
import os, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
rclpy.init(); n = Node("imu"); pub = n.create_publisher(Imu, "imu_raw", 10); s = {"k": 0}
def tick():
    if os.path.exists(os.environ["GYRO_STOP"]): return
    s["k"] += 1; m = Imu(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = "imu_link"
    m.angular_velocity.z = 0.414 - (35.74 if s["k"] % 56 == 0 else 0.0); pub.publish(m)
n.create_timer(1 / 28, tick); rclpy.spin(n)
"""
LAUNCH = """
import sys
sys.path.insert(0, {kit!r})
import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
spec = importlib.util.spec_from_file_location("k", {kit!r} + "/real_pode.launch.py")
k = importlib.util.module_from_spec(spec); spec.loader.exec_module(k)
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("bringup_joint_states", default_value="true"),
                              *k._ekf("pode1")])
"""


def _package(prefix, name, exe, body):
    (prefix / "share" / "ament_index" / "resource_index" / "packages").mkdir(parents=True, exist_ok=True)
    (prefix / "share" / "ament_index" / "resource_index" / "packages" / name).write_text("")
    (prefix / "share" / name / "config").mkdir(parents=True)
    (prefix / "share" / name / "config" / "pinky_params.yaml").write_text("/**:\n  ros__parameters: {}\n")
    f = prefix / "lib" / name / exe
    f.parent.mkdir(parents=True)
    f.write_text(f"#!{sys.executable}\n" + textwrap.dedent(body))
    f.chmod(f.stat().st_mode | stat.S_IEXEC)


def test_only_the_ekf_publishes_odom_and_its_tf(tmp_path, monkeypatch):
    prefix, stop, wheel_stop = tmp_path / "fake", tmp_path / "gyro_stop", tmp_path / "wheel_stop"
    _package(prefix, "pinky_bringup", "bringup", WHEEL)
    _package(prefix, "pinky_imu_bno055", "main_node", GYRO)
    (tmp_path / "ekf.launch.py").write_text(LAUNCH.format(kit=str(KIT)))
    monkeypatch.setenv("AMENT_PREFIX_PATH", f"{prefix}:{os.environ['AMENT_PREFIX_PATH']}")
    monkeypatch.setenv("ROS_DOMAIN_ID", "94")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("GYRO_STOP", str(stop))
    monkeypatch.setenv("WHEEL_STOP", str(wheel_stop))
    for name in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_STATIC_PEERS"):
        monkeypatch.delenv(name, raising=False)
    import rclpy
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    log = (tmp_path / "log").open("w")
    proc = subprocess.Popen(["ros2", "launch", str(tmp_path / "ekf.launch.py")], stdout=log, stderr=log,
                            start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("watch")
    rate, pairs = [], []
    node.create_subscription(Odometry, "/pode1/odom", lambda m: rate.append(m.twist.twist.angular.z), 50)
    node.create_subscription(TFMessage, "/pode1/tf", lambda m: pairs.extend(
        (t.header.frame_id, t.child_frame_id) for t in m.transforms), 50)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    try:
        end = time.monotonic() + 30
        while not rate and time.monotonic() < end:
            spin(0.2)
        spin(2.0)
        rate.clear()
        spin(5.0)
        owner = {t: sorted(i.node_name for i in node.get_publishers_info_by_topic(f"/pode1/{t}"))
                 for t in ("odom", "odom_wheel", "tf", "tf_wheel")}
        with_gyro = list(rate)
        stop.write_text("")
        spin(2.0)
        rate.clear()
        spin(1.0)
        before = (tmp_path / "log").read_text()
        wheel_stop.write_text("")
        spin(3.0)
        after = (tmp_path / "log").read_text()
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()
    said = (tmp_path / "log").read_text()
    assert owner == {"odom": ["ekf_filter_node"], "tf": ["ekf_filter_node"],
                     "odom_wheel": ["pinky_bringup"], "tf_wheel": ["pinky_bringup"]}, said
    assert set(pairs) == {("odom", "base_footprint")}
    # 크기를 고친 자이로(0.4)를 따르고 튄 값에 흔들리지 않는다
    assert len(with_gyro) > 100 and all(math.isclose(w, 0.4, abs_tol=0.02) for w in with_gyro), said
    # 자이로가 끊기면 바퀴 값(0.5)으로 넘어간다
    assert rate and all(math.isclose(w, 0.5, abs_tol=0.02) for w in rate), said
    # 바퀴 odom이 끊기면 gyro_fix가 끝난다(실물 launch는 하나라도 끝나면 모두 내린다)
    assert "process has" not in before and "[gyro_fix-" in after.split("process has")[0].splitlines()[-1], said
