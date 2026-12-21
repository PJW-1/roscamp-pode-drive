"""검출 대역(person_detections.py) 시험. 계산은 ROS 없이, 노드는 ROS가 있으면 따로 띄워 본다."""
import math
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import person_detections as P  # noqa: E402

HERE = Path(__file__).resolve().parent
DOMAIN = 44


def test_nearest_point_of_person_and_box():
    assert P.nearest_point(P.Disc(1.0, 0.0, 0.2), 0.0, 0.0) == pytest.approx((0.8, 0.0))
    box = P.Rect(1.0, 0.0, math.pi / 2, 0.4, 0.2)   # 90° 돌아 x 폭 0.2, y 폭 0.4
    assert P.nearest_point(box, 0.0, 0.0) == pytest.approx((0.9, 0.0))


def test_field_of_view_and_range():
    p = P.StandInParams(dropout=0.0, noise_std_m=0.0)
    rng = random.Random(0)
    shapes = [("person", P.Disc(0.8, 0.0, 0.1)),    # 앞 0.7 m
              ("person", P.Disc(0.5, 0.5, 0.1)),    # 왼쪽 45°: 시야 31° 밖
              ("person", P.Disc(1.5, 0.0, 0.1))]    # 1.4 m: 거리 밖
    assert P.seen((0.0, 0.0, 0.0), shapes, p, rng) == [("person", pytest.approx(0.7), 0.0)]
    # 로봇이 왼쪽(+y)을 보면 왼쪽 앞 사람이 로봇 기준 앞쪽에 들어온다
    (kind, x, y), = P.seen((0.0, 0.0, math.pi / 4), shapes[1:2], p, rng)
    assert (x, y) == pytest.approx((math.hypot(0.5, 0.5) - 0.1, 0.0))


def test_dropout_and_noise():
    p = P.StandInParams()
    rng = random.Random(5)
    shapes = [("person", P.Disc(0.8, 0.0, 0.1))]
    got = [P.seen((0.0, 0.0, 0.0), shapes, p, rng) for _ in range(4000)]
    kept = [g[0] for g in got if g]
    assert len(kept) / len(got) == pytest.approx(1 - 0.15, abs=0.02)
    xs = [x for _, x, _ in kept]
    mean = sum(xs) / len(xs)
    std = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs))
    assert mean == pytest.approx(0.7, abs=0.003) and std == pytest.approx(0.02, abs=0.003)


def test_delay_line():
    line = P.DelayLine(0.2)
    line.push(10.0, ["a"])
    line.push(10.1, ["b"])
    assert line.due(10.19) == []
    assert line.due(10.2) == [(10.0, ["a"])]
    assert line.due(10.35) == [(10.1, ["b"])]


@pytest.mark.skipif(os.environ.get("ROS_DISTRO") is None, reason="ROS not sourced")
def test_node_publishes_delayed_detections_with_detector_stamps():
    rclpy = pytest.importorskip("rclpy")
    from nav_msgs.msg import Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from vision_msgs.msg import Detection3DArray
    from visualization_msgs.msg import Marker, MarkerArray

    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    env.pop("ROS_DISCOVERY_SERVER", None)
    proc = subprocess.Popen([sys.executable, str(HERE / "person_detections.py"), "--ros-args",
                             "-r", "__ns:=/pode1", "-p", "dropout:=0.0", "-p", "noise_std_m:=0.0"],
                            env=env)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=DOMAIN)
    node = rclpy.create_node("peer", context=ctx)
    got = []
    node.create_subscription(Detection3DArray, "/pode1/vision/detections",
                             lambda m: got.append((node.get_clock().now().nanoseconds * 1e-9, m)),
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
    pose = node.create_publisher(Odometry, "/pode1/sim/truth", qos_profile_sensor_data)
    persons = node.create_publisher(MarkerArray, "/sim/person_markers", QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    m = Marker(type=Marker.CYLINDER, action=Marker.ADD, ns="persons", id=0)
    m.header.frame_id = "map"
    m.pose.position.x, m.pose.position.y = 1.8, 1.0
    m.scale.x = m.scale.y = 0.3
    persons.publish(MarkerArray(markers=[m]))

    sent = set()

    def send():
        o = Odometry()
        o.header.frame_id = "map"
        o.header.stamp = node.get_clock().now().to_msg()
        sent.add((o.header.stamp.sec, o.header.stamp.nanosec))
        o.pose.pose.position.x, o.pose.pose.position.y = 1.0, 1.0
        o.pose.pose.orientation.w = 1.0
        pose.publish(o)

    node.create_timer(0.05, send)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    try:
        end = time.monotonic() + 15.0
        while time.monotonic() < end and sum(1 for _, g in got if g.detections) < 10:
            ex.spin_once(timeout_sec=0.05)
        full = [(t, g) for t, g in got if g.detections]
        assert len(full) >= 10
        for t, g in full[-5:]:
            (d,) = g.detections
            assert g.header.frame_id == d.header.frame_id == "base_footprint"
            assert d.header.stamp == g.header.stamp
            assert (g.header.stamp.sec, g.header.stamp.nanosec) in sent   # 판단에 쓴 자세의 시각
            assert d.results[0].hypothesis.class_id == "person"
            assert (d.bbox.center.position.x, d.bbox.center.position.y) == pytest.approx((0.65, 0.0))
            late = t - (g.header.stamp.sec + g.header.stamp.nanosec * 1e-9)
            assert 0.19 <= late <= 0.4
    finally:
        proc.terminate()
        proc.wait(timeout=10)
        ex.shutdown()
        node.destroy_node()
        ctx.try_shutdown()
