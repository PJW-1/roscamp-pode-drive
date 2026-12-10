"""회전 안전 옮기기 경로를 기록 토픽(rotate_guard/path)으로 내는지 실제 토픽으로 본다(12-11 사용자 결정 1a)."""
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")

from conftest import wait_until  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from pode_fsm.commands import SendPath  # noqa: E402
from rclpy.node import Node  # noqa: E402
from test_ros_fsm import start  # noqa: E402


class Listener(Node):
    def __init__(self):
        super().__init__("guard_path_listener")
        self.got = []
        self.create_subscription(Path, "/rotate_guard/path", self.got.append, 10)


def test_fix_paths_go_to_the_record_topic_and_leg_paths_do_not(harness):
    start(harness, rotate_guard=True)
    fsm = harness.nodes[1]
    listen = harness.add(Listener())
    assert wait_until(lambda: fsm._guard_path_pub.get_subscription_count() > 0, 3.0)
    fsm._run([SendPath(901, [(0.10, 0.20, 0.0), (0.30, 0.20, 0.0)], guard="go")])
    assert wait_until(lambda: listen.got, 3.0)
    msg = listen.got[0]
    assert msg.header.frame_id == "map"
    assert [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in msg.poses] == [(0.1, 0.2), (0.3, 0.2)]
    fsm._run([SendPath(902, [(0.10, 0.20, 0.0)])])
    assert not wait_until(lambda: len(listen.got) > 1, 1.0)


def test_no_record_topic_while_the_rotate_guard_is_off(harness):
    start(harness)
    assert harness.nodes[1]._guard_path_pub is None
