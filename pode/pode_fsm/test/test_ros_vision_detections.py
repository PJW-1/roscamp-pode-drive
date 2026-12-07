"""vision/detections 받기 연결. 켜면 구독이 생기고, 끄면 없고 vision_msgs도 import하지 않는다."""
import os
import subprocess
import sys
import textwrap
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("nav2_msgs.action")

from conftest import CONTRACT, wait_until  # noqa: E402
from fleet_interfaces.msg import RobotState  # noqa: E402
from test_ros_fsm import start  # noqa: E402

# 상대 이름이라 노드 이름 공간을 따른다: 시험 노드는 "/"에, 실물은 /podeN에 뜬다
TOPIC = "/vision/detections"


def _peer(harness):
    from rclpy.node import Node
    return harness.add(Node("vision_peer"))


def _force_blocked(node):
    # 막힘 상태 · 자세 · 막은 지점을 고정한다: 로봇 map (1, 2)에서 +x, 막은 지점 (1.3, 2)
    stamp = node.get_clock().now().to_msg()
    node._fsm.state = lambda: RobotState.STATE_BLOCKED
    node._pose = lambda: (1.0, 2.0, 0.0, stamp)
    node._obstacle_ahead = lambda pose: (1.3, 2.0) if pose is not None else None


def _kind_after(probe, t0):
    # t0 뒤에 온 BLOCKED 보고의 obstacle_kind
    def blocked():
        return [m for t, m in list(probe.states) if t >= t0 and m.state == RobotState.STATE_BLOCKED]
    assert wait_until(lambda: len(blocked()) >= 2, 5.0)
    return blocked()[-1].obstacle_kind


def test_on_subscribes_to_vision_detections_and_keeps_the_message(harness):
    pytest.importorskip("vision_msgs.msg")
    from rclpy.qos import QoSProfile
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
    _, probe = start(harness, nav=False, vision_detections=True)
    node = harness.nodes[0]
    peer = _peer(harness)
    assert node.get_namespace() == "/"
    assert wait_until(lambda: peer.count_subscribers(TOPIC) >= 1, 5.0)
    pub = peer.create_publisher(Detection3DArray, TOPIC, QoSProfile(depth=5))
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id, hyp.hypothesis.score = "person", 0.9
    d = Detection3D(results=[hyp])
    d.bbox.center.position.x = 0.3

    def got():
        pub.publish(Detection3DArray(detections=[d]))
        rx = node._vision_rx
        return rx is not None and rx[1] == (("person", 0.9, 0.3, 0.0),)
    assert wait_until(got, 5.0, step=0.1)
    # 받은 사람이 막은 지점에 있으면 BLOCKED 보고에 person이 실린다
    # 내는 쪽처럼 10 Hz로 계속 낸다
    peer.create_timer(0.1, lambda: pub.publish(Detection3DArray(detections=[d])))
    _force_blocked(node)
    assert _kind_after(probe, time.monotonic()) == RobotState.OBSTACLE_PERSON


def test_on_without_messages_reports_unknown(harness):
    pytest.importorskip("vision_msgs.msg")
    _, probe = start(harness, nav=False, vision_detections=True)
    _force_blocked(harness.nodes[0])
    assert _kind_after(probe, time.monotonic()) == RobotState.OBSTACLE_UNKNOWN


def test_off_has_no_vision_subscription_and_reports_unknown(harness):
    _, probe = start(harness, nav=False)
    node = harness.nodes[0]
    peer = _peer(harness)
    # 노드가 다 뜬 뒤에도 구독이 없어야 한다
    assert wait_until(lambda: peer.count_publishers("/pode1/state") >= 1, 5.0)
    assert not wait_until(lambda: peer.count_subscribers(TOPIC) >= 1, 1.0)
    # 끄면 사람 판단이 있어도 지금처럼 unknown
    node._vision_rx = (time.monotonic(), (("person", 0.9, 0.3, 0.0),))
    _force_blocked(node)
    assert _kind_after(probe, time.monotonic()) == RobotState.OBSTACLE_UNKNOWN


def test_off_does_not_import_vision_msgs():
    code = textwrap.dedent(f"""
        import sys
        import rclpy
        from rclpy.parameter import Parameter
        from pode_fsm.node import PodeFsmNode
        rclpy.init()
        node = PodeFsmNode(parameter_overrides=[
            Parameter("robot_id", value="pode1"),
            Parameter("contract_file", value={str(CONTRACT)!r}),
            Parameter("loc_trust", value=False)])
        loaded = "vision_msgs" in sys.modules
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
        print("LOADED" if loaded else "CLEAN")
    """)
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                         timeout=60, env=dict(os.environ))
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip().splitlines()[-1] == "CLEAN"
