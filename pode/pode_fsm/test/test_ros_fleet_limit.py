"""관제 속도 상한 토픽(fleet_speed_limit, TwistStamped)을 실제 노드로 본다: 받으면 Nav2 speed_limit으로, 끊기면 원래 속도로."""
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")

from conftest import wait_until  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from test_ros_fsm import start  # noqa: E402
from test_ros_order import order_goal, seg  # noqa: E402

TOPIC = "/pode1/fleet_speed_limit"
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.VOLATILE)


def fsm_node(harness):
    return next(n for n in harness.nodes if n.get_name() == "pode_fsm")


def subscribed(harness):
    return [s for s in fsm_node(harness).subscriptions if s.topic_name == TOPIC]


def test_off_by_default_there_is_no_subscription(harness):
    start(harness)
    assert subscribed(harness) == []


def test_the_topic_limits_the_running_order_and_silence_lifts_it(harness):
    fake, probe = start(harness, fleet_speed_limit=True)
    [sub] = subscribed(harness)
    assert (sub.qos_profile.reliability, sub.qos_profile.durability) == (
        ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE)
    pub = probe.create_publisher(TwistStamped, TOPIC, QOS)
    assert wait_until(lambda: pub.get_subscription_count() == 1, 5.0)
    fsm = fsm_node(harness)
    fake.speed = 0.005  # 판이 도는 동안 주문이 끝나지 않게
    handle = probe.send(order_goal([seg(1, "P-3", "P-4"), seg(2, "P-4", "P-5")], []))
    assert handle.accepted

    def send(order_id, mps):
        msg = TwistStamped()
        msg.header.frame_id = order_id
        msg.twist.linear.x = mps
        pub.publish(msg)
    send("another", 0.03)
    time.sleep(0.3)
    assert 0.03 not in fake.speed_limits
    at = time.monotonic()
    send("o1", 0.07)
    assert wait_until(lambda: fake.speed_limits and fake.speed_limits[-1] == 0.07, 1.0)
    assert wait_until(lambda: fake.speed_limits[-1] == 0.0, 4.5)
    assert 2.9 < time.monotonic() - at < 3.5
    assert fsm._fsm.has_goal(), "the order still runs"
