"""merge_slowdown: 관제가 낸 PaceCmd를 로봇의 fleet_speed_limit(TwistStamped)로 보낸다. 꺼져 있으면 발행자도 없다."""
import os

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

import yaml  # noqa: E402
from fleet_core.common.commands import PaceCmd  # noqa: E402
from fleet_core.common.params import DEFAULT_PARAMS  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy  # noqa: E402

pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID", "") in ("", "6")
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST",
    reason="set ROS_DOMAIN_ID (not 6) and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first")


@pytest.fixture
def make(tmp_path):
    made = []

    def node(on):
        data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
        path = tmp_path / "params.yaml"
        path.write_text(yaml.safe_dump({**data, "merge_slowdown": on}), encoding="utf-8")
        rclpy.init(args=["--ros-args", "-p", "robots:=[pode1, pode2, pode3]", "-p",
                         "cleaners:=pode3", "-p", f"params_file:={path}"])
        made.append(FleetManagerNode())
        return made[-1]
    yield node
    for n in made:
        n.destroy_node()
    rclpy.shutdown()


def limits(node):
    return {p.topic_name: p for p in node.publishers if "fleet_speed_limit" in p.topic_name}


def test_off_there_is_no_publisher(make):
    assert limits(make(False)) == {}


def test_on_every_transport_robot_gets_a_reliable_publisher(make):
    pubs = limits(make(True))
    assert set(pubs) == {"/pode1/fleet_speed_limit", "/pode2/fleet_speed_limit"}
    for p in pubs.values():
        qos = p.qos_profile
        assert p.msg_type is TwistStamped
        assert (qos.depth, qos.reliability, qos.durability) == (
            1, ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE)


@pytest.mark.parametrize("mps", [0.07, 0.0])
def test_a_pace_command_goes_to_its_robot_with_the_order_id(make, monkeypatch, mps):
    node = make(True)
    sent = []

    class Pub:
        def __init__(self, robot):
            self.robot = robot

        def publish(self, msg):
            sent.append((self.robot, msg))
    monkeypatch.setattr(node, "_pace_pubs", {r: Pub(r) for r in ("pode1", "pode2")})
    node._dispatch(PaceCmd("pode2", 9, mps, "o7"), 12.25)
    [(robot, msg)] = sent
    assert robot == "pode2"
    assert (msg.header.frame_id, msg.twist.linear.x) == ("o7", mps)
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 250_000_000)
