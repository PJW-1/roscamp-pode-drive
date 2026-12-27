"""agent_recovery 위치 고치기: 찾은 자세를 AMCL initialpose로 한 번 보내고, 발행자가 없으면 적기만 한다(그래프 없이)."""
import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from builtin_interfaces.msg import Time  # noqa: E402
from fleet_core.common.commands import SetPoseCmd  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402


def node_with(publishers):
    log, clock = MagicMock(), MagicMock()
    clock.now.return_value.to_msg.return_value = Time(sec=7)
    return SimpleNamespace(_initial_pose=publishers, get_logger=lambda: log, get_clock=lambda: clock), log


def test_the_found_pose_goes_to_amcl_in_the_map_frame():
    pub = MagicMock()
    node, _ = node_with({"pode1": pub})
    FleetManagerNode._set_pose(node, SetPoseCmd("pode1", 0.4, 0.89, math.radians(90)))
    (msg,), _ = pub.publish.call_args
    assert pub.publish.call_count == 1
    assert msg.header.frame_id == "map" and msg.header.stamp.sec == 7
    p, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
    assert (p.x, p.y) == (0.4, 0.89)
    assert 2 * math.atan2(q.z, q.w) == pytest.approx(math.radians(90))
    assert cov[0] == cov[7] == pytest.approx(0.03 ** 2) and cov[35] == pytest.approx(math.radians(5) ** 2)
    assert sum(1 for c in cov if c) == 3


def test_without_a_publisher_it_is_only_logged():
    node, log = node_with({})
    FleetManagerNode._set_pose(node, SetPoseCmd("pode9", 0.4, 0.89, 0.0))
    assert log.warning.call_count == 1
