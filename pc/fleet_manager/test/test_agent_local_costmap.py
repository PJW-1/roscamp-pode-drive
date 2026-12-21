"""agent_recovery: 운반 로봇의 local costmap(odom 틀)과 map -> odom을 짝지어 코어에 넘긴다(그래프 없이 + 켜고 끈 구독)."""
import math
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_manager import adapters  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402


def transform(parent, child, x=0.0, y=0.0, yaw=0.0):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def grid(frame="odom"):
    msg = OccupancyGrid()
    msg.header.frame_id = frame
    msg.info.resolution = 0.5
    msg.info.width, msg.info.height = 4, 2
    msg.info.origin.orientation.w = 1.0
    msg.data = [100, 99, 0, 0, 0, 100, 100, 0]
    return msg


def node(age_s=1.5):
    log, core = MagicMock(), MagicMock()
    core.params = SimpleNamespace(agent_map_age_s=age_s)
    return SimpleNamespace(_map_odom={}, core=core, get_logger=lambda: log), log


def test_map_to_odom_picks_only_that_transform():
    odom = transform("odom", "base_footprint", 9.0, 9.0)
    assert adapters.map_to_odom(TFMessage(transforms=[odom])) is None
    x, y, yaw = adapters.map_to_odom(TFMessage(transforms=[odom, transform("map", "odom", 0.5, -0.2, 2.5)]))
    assert (x, y) == (0.5, -0.2) and yaw == pytest.approx(2.5)
    assert adapters.map_to_odom(TFMessage(transforms=[transform("/map", "/odom", 1.0)]))[0] == 1.0


def test_the_grid_goes_to_the_core_with_the_newest_map_to_odom():
    n, _ = node()
    FleetManagerNode._on_local_costmap(n, "pode1", grid())
    assert not n.core.on_local_costmap.called  # map에서 어디인지 모르면 넘기지 않는다
    FleetManagerNode._on_agent_tf(n, "pode1", TFMessage(transforms=[transform("map", "odom", 0.1)]))
    FleetManagerNode._on_agent_tf(n, "pode1", TFMessage(transforms=[transform("map", "odom", 0.2)]))
    FleetManagerNode._on_agent_tf(n, "pode1", TFMessage(transforms=[transform("odom", "base_link", 7.0)]))
    FleetManagerNode._on_local_costmap(n, "pode2", grid())  # 다른 로봇의 틀을 쓰지 않는다
    assert not n.core.on_local_costmap.called
    FleetManagerNode._on_local_costmap(n, "pode1", grid())
    n.core.on_local_costmap.assert_called_once_with(
        "pode1", 0.5, 0.0, 0.0, 4, 2, [(0, 1), (5, 2)], (0.2, 0.0, 0.0))


def test_an_old_transform_or_a_map_frame_grid_is_not_used():
    n, log = node(age_s=0.05)
    FleetManagerNode._on_agent_tf(n, "pode1", TFMessage(transforms=[transform("map", "odom", 0.1)]))
    time.sleep(0.1)
    FleetManagerNode._on_local_costmap(n, "pode1", grid())
    FleetManagerNode._on_agent_tf(n, "pode1", TFMessage(transforms=[transform("map", "odom", 0.1)]))
    FleetManagerNode._on_local_costmap(n, "pode1", grid("map"))
    assert not n.core.on_local_costmap.called and log.warning.call_count == 1


@pytest.mark.parametrize("on", [False, True])
def test_only_the_transports_are_listened_to_and_only_when_it_is_on(on, tmp_path):
    import yaml
    from fleet_core.common.params import DEFAULT_PARAMS
    data = yaml.safe_load(DEFAULT_PARAMS.read_text(encoding="utf-8"))
    assert data["agent_recovery"] is False
    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump({**data, "agent_recovery": on}), encoding="utf-8")
    rclpy.init(args=["--ros-args", "-p", f"params_file:={path}", "-p", "robots:=[pode1, pode3]",
                     "-p", "cleaners:=pode3"])
    try:
        made = FleetManagerNode()
        try:
            topics = {s.topic_name for s in made.subscriptions}
        finally:
            made.destroy_node()
    finally:
        rclpy.shutdown()
    for tail in ("local_costmap/costmap", "tf"):
        assert (f"/pode1/{tail}" in topics) is on, tail
        assert f"/pode3/{tail}" not in topics, tail  # 청소 로봇은 에이전트가 맡지 않는다
    assert "/pode1/global_costmap/costmap" not in topics  # 금지 구역 칸이 섞인 전역 지도는 쓰지 않는다
