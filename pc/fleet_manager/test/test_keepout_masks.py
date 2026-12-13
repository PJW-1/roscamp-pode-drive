"""움직이는 keepout(keepout_dynamic): 로봇마다 마스크를 처음과 쥔 구역이 바뀔 때만 만들고, map_server가 정적 PGM에서
읽는 것과 같은 크기 · 원점 · 칸 값(막힘 100, 열림 0)으로 낸다."""
from pathlib import Path

import pytest
import yaml
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.keepout import pgm_size
from fleet_manager.keepout_masks import KeepoutMasks

REPO = Path(__file__).resolve().parents[3]
SHIPPED = REPO / "sim" / "fleet_gz_sim" / "maps" / "arena_v7_keepout.yaml"
ROBOTS = ["pode1", "pode2"]


@pytest.fixture
def masks():
    if not SHIPPED.exists():
        pytest.skip("the simulation maps are not in this tree")
    return KeepoutMasks(load_fleet_map("v7"), str(SHIPPED), ROBOTS)


def static_cells():
    """map_server(trinary, negate 0)가 정적 PGM에서 읽는 칸 값: 검정(0) 100, 흰색(254) 0. 줄은 원점(아래)부터."""
    info = yaml.safe_load(SHIPPED.read_text(encoding="utf-8"))
    data = (SHIPPED.parent / info["image"]).read_bytes()
    width, height = pgm_size(data)
    pixels = data[len(data) - width * height:]
    assert set(pixels) <= {0, 254}
    rows = [pixels[i * width:(i + 1) * width] for i in range(height)][::-1]
    return [100 if p <= 255 * (1 - info["occupied_thresh"]) else 0 for row in rows for p in row]


def test_the_grid_has_the_size_and_origin_of_the_static_mask(masks):
    info = yaml.safe_load(SHIPPED.read_text(encoding="utf-8"))
    assert (masks.resolution, masks.origin) == (info["resolution"], tuple(info["origin"][:2]))
    image = (SHIPPED.parent / info["image"]).read_bytes()
    assert (masks.width, masks.height) == pgm_size(image)


def test_with_nothing_held_the_cells_are_what_map_server_reads_from_the_static_pgm(masks):
    assert masks.data(frozenset()) == static_cells()


def test_a_mask_goes_out_at_start_and_again_only_when_the_held_set_changes(masks):
    held = {"pode1": ["HALL"], "pode2": ["HALL"]}
    first = masks.changed(lambda robot: held[robot])
    assert set(first) == {"pode1", "pode2"}
    assert masks.changed(lambda robot: held[robot]) == {}
    held["pode1"] = ["HALL", "WORK_DOCK"]
    again = masks.changed(lambda robot: held[robot])
    assert list(again) == ["pode1"]
    opened, data = again["pode1"]
    assert opened == frozenset({"HALL", "WORK_DOCK"})
    assert sum(data) < sum(first["pode1"][1]), "fewer closed cells"
    held["pode1"] = ["WORK_DOCK", "HALL"]  # 순서만 바뀜
    assert masks.changed(lambda robot: held[robot]) == {}
    held["pode1"] = ["HALL"]
    assert masks.changed(lambda robot: held[robot])["pode1"][1] == first["pode1"][1]


def test_the_message_is_a_map_frame_grid_with_no_rotation(masks):
    pytest.importorskip("rclpy")
    pytest.importorskip("fleet_interfaces")
    from fleet_manager import adapters
    data = masks.data(frozenset())
    msg = adapters.keepout_mask_msg(masks, data, 12.5)
    assert msg.header.frame_id == "map"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 500_000_000)
    assert (msg.info.width, msg.info.height) == (masks.width, masks.height)
    assert msg.info.resolution == pytest.approx(masks.resolution)
    assert (msg.info.origin.position.x, msg.info.origin.position.y) == pytest.approx(masks.origin)
    assert msg.info.origin.orientation.w == 1.0
    assert list(msg.data) == data
    assert set(msg.data) == {0, 100}


# ---- 노드: keepout_dynamic이면 로봇마다 latched 마스크를 낸다(그래프에 참여하므로 분리된 도메인에서만) ----

def _isolated():
    import os
    return (os.environ.get("ROS_DOMAIN_ID", "") not in ("", "6")
            and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST")


def _dynamic_params(tmp_path):
    from fleet_core.common.params import DEFAULT_PARAMS
    text = DEFAULT_PARAMS.read_text(encoding="utf-8")
    path = tmp_path / "fleet_params_dynamic.yaml"
    path.write_text(text.replace("keepout_dynamic: false", "keepout_dynamic: true"),
                    encoding="utf-8")
    return path


def test_the_node_refuses_keepout_dynamic_without_the_mask_yaml(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("fleet_interfaces")
    if not _isolated():
        pytest.skip("set ROS_DOMAIN_ID (not 6) and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first")
    from fleet_manager.fleet_manager_node import FleetManagerNode
    rclpy.init(args=["--ros-args", "-p", "robots:=[pode1]", "-p", "map_file:=v7",
                     "-p", f"params_file:={_dynamic_params(tmp_path)}"])
    try:
        with pytest.raises(ValueError, match="keepout_mask"):
            FleetManagerNode()
    finally:
        rclpy.shutdown()


def test_a_late_subscriber_gets_the_latched_mask_of_each_robot(tmp_path, masks):
    import threading
    import time

    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("fleet_interfaces")
    if not _isolated():
        pytest.skip("set ROS_DOMAIN_ID (not 6) and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first")
    from fleet_manager.fleet_manager_node import FleetManagerNode
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    rclpy.init(args=["--ros-args", "-p", "robots:=[pode1, pode2]", "-p", "map_file:=v7",
                     "-p", f"params_file:={_dynamic_params(tmp_path)}",
                     "-p", f"keepout_mask:={SHIPPED}"])
    try:
        fms = FleetManagerNode()
        late = rclpy.create_node("late_keepout_filter")
        got = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in ROBOTS:
            late.create_subscription(OccupancyGrid, f"/{robot}/keepout_filter_mask",
                                     lambda msg, r=robot: got.setdefault(r, msg), qos)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(fms)
        executor.add_node(late)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            until = time.monotonic() + 10.0
            while len(got) < len(ROBOTS) and time.monotonic() < until:
                time.sleep(0.05)
        finally:
            executor.shutdown()
            thread.join(timeout=5)
            late.destroy_node()
            fms.destroy_node()
    finally:
        rclpy.shutdown()
    assert set(got) == set(ROBOTS)
    for msg in got.values():
        assert msg.header.frame_id == "map"
        assert (msg.info.width, msg.info.height) == (masks.width, masks.height)
        assert list(msg.data) == static_cells(), "nothing held yet: the static mask"
