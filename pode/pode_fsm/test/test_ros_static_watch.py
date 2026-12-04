"""static_watch_topic(TT-75): 비면(기본) 구독하지 않고,
주면 입력 노드가 FollowWall static_watch를 받는다."""
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")
pytest.importorskip("pode_follow_wall.msg")

from conftest import CONTRACT, wait_until  # noqa: E402


def _node(rclpy_session, **params):
    from pode_fsm.node import PodeFsmNode
    from rclpy.parameter import Parameter
    overrides = [Parameter("contract_file", value=str(CONTRACT))]
    overrides += [Parameter(k, value=v) for k, v in params.items()]
    return PodeFsmNode(namespace="pode8", parameter_overrides=overrides)


def test_by_default_there_is_no_static_watch_subscription(rclpy_session):
    node = _node(rclpy_session)
    try:
        assert node.get_parameter("static_watch_topic").value == ""
        assert node._fsm.p.static_watch is False
        topics = {s.topic_name for s in node._inputs.node.subscriptions}
        topics |= {s.topic_name for s in node.subscriptions}
        assert not [t for t in topics if t.endswith("static_watch")]
    finally:
        node.stop()
        node.destroy_node()


def test_the_input_node_takes_the_static_watch(harness):
    from pode_follow_wall.msg import StaticWatch
    from rclpy.node import Node
    fsm = harness.add(_node(None, static_watch_topic="controller_server/FollowWall/static_watch"))
    topic = "/pode8/controller_server/FollowWall/static_watch"
    assert topic in {s.topic_name for s in fsm._inputs.node.subscriptions}
    assert topic not in {s.topic_name for s in fsm.subscriptions}
    # 감지기를 받으면 성공을 success_hold_s 미뤄 늦게 온 의심도 본다
    assert fsm._fsm.p.static_watch is True
    pub_node = harness.add(Node("static_watch_pub"))
    pub = pub_node.create_publisher(StaticWatch, topic, 10)
    msg = StaticWatch(obstacle=True, points=12, distance=0.2)
    msg.point.x, msg.point.y = 1.0, 2.0

    def seen():
        pub.publish(msg)
        return fsm._fsm.static_point(time.monotonic()) == (1.0, 2.0)
    assert wait_until(seen, 5.0, step=0.1)


def test_a_resend_of_the_same_goal_keeps_the_flag_gate_time(rclpy_session):
    """12-05 검토: 같은 goal을 다시 보내도 늦은 의심을 거르는 시각은 첫 SendPath 그대로,
    새 goal이면 새로 잡는다."""
    from test_core import move, no_obstacle, ready
    node = _node(rclpy_session, static_watch_topic="controller_server/FollowWall/static_watch")
    try:
        core = ready(static_watch=True, follow_watch_s=1.0)
        [first] = [c for c in move(core, "g1", 0.0) if type(c).__name__ == "SendPath"]
        again = core.follow_stale(first.seq, 2.0, (0.35, 1.55, 1.57), no_obstacle)
        [other] = [c for c in move(core, "g2", 3.0) if type(c).__name__ == "SendPath"]
        node._run([first])
        sent = node._flag_gate.sent_ns
        assert sent is not None
        time.sleep(0.01)
        node._run(again)
        assert node._flag_gate.sent_ns == sent
        time.sleep(0.01)
        node._run([other])
        assert node._flag_gate.sent_ns > sent
    finally:
        node.stop()
        node.destroy_node()
