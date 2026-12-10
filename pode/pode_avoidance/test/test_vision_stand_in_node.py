"""VisionStandIn 노드: 상자 표시와 실제 자세로 원뿔 안의 면 점을 내는지 본다(rclpy 필요)."""
import math
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("sensor_msgs_py")

from builtin_interfaces.msg import Time  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

MARKER_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _running(frame="map", **extra):
    rclpy.init()
    from pode_avoidance.vision_stand_in import VisionStandIn
    node = VisionStandIn(namespace="/pode1", parameter_overrides=[
        Parameter("rate_hz", value=20.0), Parameter("frame_id", value=frame),
        *(Parameter(name, value=value) for name, value in extra.items())])
    other = rclpy.create_node("other_side")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(other)
    return node, other, executor


@pytest.fixture
def running():
    node, other, executor = _running()
    yield node, other, executor
    executor.shutdown()
    node.destroy_node()
    other.destroy_node()
    rclpy.try_shutdown()


def _spin_until(executor, done, seconds=3.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        executor.spin_once(timeout_sec=0.05)
    return done()


def _boxes(*centres, deleteall=True):
    out = MarkerArray()
    if deleteall:
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
    for number, (x, y) in enumerate(centres):
        cube = Marker()
        cube.header.frame_id = "map"
        cube.ns, cube.id, cube.type, cube.action = "obstacles", number, Marker.CUBE, Marker.ADD
        cube.pose.position.x, cube.pose.position.y, cube.pose.position.z = x, y, 0.06
        cube.pose.orientation.w = 1.0
        cube.scale.x = cube.scale.y = cube.scale.z = 0.12
        label = Marker()
        label.header.frame_id = "map"
        label.ns, label.id, label.type = "obstacle_labels", number, Marker.TEXT_VIEW_FACING
        label.pose.position.x, label.pose.position.y = x, y
        out.markers += [cube, label]
    return out


def _truth(x, y, yaw, sec):
    msg = Odometry()
    msg.header.frame_id = "map"
    msg.header.stamp = Time(sec=sec, nanosec=5)
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def _points(cloud):
    return [(float(p[0]), float(p[1]), float(p[2]))
            for p in point_cloud2.read_points(cloud, field_names=("x", "y", "z"))
            if abs(float(p[0])) < 100.0]


def _wire(other):
    clouds = []
    other.create_subscription(PointCloud2, "/pode1/vision_obstacles", clouds.append, 10)
    markers = other.create_publisher(MarkerArray, "/sim/obstacle_markers", MARKER_QOS)
    truth = other.create_publisher(Odometry, "/pode1/sim/truth", 10)
    return clouds, markers, truth


def test_a_box_ahead_comes_out_as_points_on_its_near_face_with_the_pose_stamp(running):
    node, other, executor = running
    clouds, markers, truth = _wire(other)
    markers.publish(_boxes((0.9, 0.5), (0.2, 0.5)))
    _spin_until(executor, lambda: len(node.boxes) == 2)
    assert len(node.boxes) == 2, "the label markers are not boxes"

    def latest_with_points():
        truth.publish(_truth(0.4, 0.5, 0.0, 7))
        return clouds and _points(clouds[-1])

    assert _spin_until(executor, latest_with_points)
    cloud = clouds[-1]
    assert cloud.header.frame_id == "map"
    assert (cloud.header.stamp.sec, cloud.header.stamp.nanosec) == (7, 5)
    assert [f.name for f in cloud.fields] == ["x", "y", "z"]
    points = _points(cloud)
    assert all(x == pytest.approx(0.84) for x, _, _ in points), "the box behind is not seen"
    assert all(0.0 <= z <= 0.12 + 1e-6 for _, _, z in points)


def test_nothing_is_sent_before_a_pose_arrives_and_an_empty_view_keeps_the_far_point(running):
    node, other, executor = running
    clouds, markers, truth = _wire(other)
    markers.publish(_boxes((0.9, 0.5)))
    _spin_until(executor, lambda: False, seconds=0.5)
    assert clouds == []
    truth.publish(_truth(0.4, 0.5, math.pi, 3))
    assert _spin_until(executor, lambda: clouds)
    assert _points(clouds[-1]) == []
    assert len(list(point_cloud2.read_points(clouds[-1]))) == 1, "never an empty cloud"


def test_deleteall_clears_the_boxes(running):
    node, other, executor = running
    _, markers, _ = _wire(other)
    markers.publish(_boxes((0.9, 0.5)))
    assert _spin_until(executor, lambda: len(node.boxes) == 1)
    markers.publish(_boxes())
    assert _spin_until(executor, lambda: not node.boxes)


def test_the_robot_frame_option_puts_the_points_relative_to_the_pose():
    node, other, executor = _running(frame="base_footprint")
    try:
        clouds, markers, truth = _wire(other)
        markers.publish(_boxes((0.9, 0.5)))
        _spin_until(executor, lambda: len(node.boxes) == 1)

        def latest_with_points():
            truth.publish(_truth(0.4, 0.5, 0.0, 2))
            return clouds and _points(clouds[-1])

        assert _spin_until(executor, latest_with_points)
        assert clouds[-1].header.frame_id == "base_footprint"
        assert all(x == pytest.approx(0.44) for x, _, _ in _points(clouds[-1]))
    finally:
        executor.shutdown()
        node.destroy_node()
        other.destroy_node()
        rclpy.try_shutdown()


def test_the_points_are_in_the_robot_frame_by_default():
    """obstacle layer는 obstacle_max_range를 점구름 틀 원점에서 재므로, map 틀 점이 map 원점에서 1.5 m 밖이어도 버려지지 않아야 한다."""
    rclpy.init()
    from pode_avoidance.vision_stand_in import VisionStandIn
    node = VisionStandIn(namespace="/pode1")
    try:
        assert node.frame_id == "base_footprint"
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("name, value", [("frame_id", "odom"), ("rate_hz", 2.0),
                                         ("fov_deg", 200.0)])
def test_bad_parameters_stop_the_node(name, value):
    rclpy.init()
    try:
        from pode_avoidance.vision_stand_in import VisionStandIn
        with pytest.raises(ValueError, match=name):
            VisionStandIn(parameter_overrides=[Parameter(name, value=value)])
    finally:
        rclpy.try_shutdown()


# ---- 판단 결과 vision/detections (publish_detections) ----
def _cylinder(x, y, diameter=0.08):
    out = MarkerArray()
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns, marker.id, marker.type, marker.action = "persons", 0, Marker.CYLINDER, Marker.ADD
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, 0.125
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = diameter
    marker.scale.z = 0.25
    out.markers.append(marker)
    return out


def _wire_detections(other):
    from vision_msgs.msg import Detection3DArray
    found = []
    other.create_subscription(Detection3DArray, "/pode1/vision/detections", found.append, 10)
    persons = other.create_publisher(MarkerArray, "/sim/person_markers", MARKER_QOS)
    return found, persons


def _kinds(msg):
    return [d.results[0].hypothesis.class_id for d in msg.detections]


def _stop(node, other, executor):
    executor.shutdown()
    node.destroy_node()
    other.destroy_node()
    rclpy.try_shutdown()


def test_detections_are_off_by_default_and_the_cloud_is_unchanged(running):
    node, other, executor = running
    clouds, markers, truth = _wire(other)
    markers.publish(_boxes((0.9, 0.5)))

    def cloud_with_points():
        truth.publish(_truth(0.4, 0.5, 0.0, 7))
        return clouds and _points(clouds[-1])

    assert _spin_until(executor, cloud_with_points)
    assert node.detections_pub is None
    assert other.count_publishers("/pode1/vision/detections") == 0


def test_a_box_in_view_comes_out_as_an_object_detection():
    pytest.importorskip("vision_msgs")
    node, other, executor = _running(publish_detections=True)
    try:
        clouds, markers, truth = _wire(other)
        found, _ = _wire_detections(other)
        markers.publish(_boxes((0.9, 0.5)))
        _spin_until(executor, lambda: len(node.boxes) == 1)

        def latest_with_one():
            truth.publish(_truth(0.4, 0.5, 0.0, 7))
            return found and len(found[-1].detections) == 1

        assert _spin_until(executor, latest_with_one)
        msg = found[-1]
        assert msg.header.frame_id == "base_footprint"
        assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (7, 5)
        [det] = msg.detections
        assert _kinds(msg) == ["object"]
        assert det.results[0].hypothesis.score == pytest.approx(1.0)
        p = det.bbox.center.position
        assert (p.x, p.y, p.z) == pytest.approx((0.44, 0.0, 0.0))
        s = det.bbox.size
        assert (s.x, s.y, s.z) == (0.0, 0.0, 0.0)
        assert clouds and _points(clouds[-1]), "the cloud still comes out"
    finally:
        _stop(node, other, executor)


def test_an_empty_view_still_sends_an_empty_detection_list():
    pytest.importorskip("vision_msgs")
    node, other, executor = _running(publish_detections=True)
    try:
        _, markers, truth = _wire(other)
        found, _ = _wire_detections(other)
        markers.publish(_boxes((0.9, 0.5)))
        truth.publish(_truth(0.4, 0.5, math.pi, 3))
        assert _spin_until(executor, lambda: found and found[-1].header.stamp.sec == 3)
        assert found[-1].detections == []
    finally:
        _stop(node, other, executor)


def test_a_person_cylinder_and_another_pode_are_named_and_survive_a_box_deleteall():
    pytest.importorskip("vision_msgs")
    node, other, executor = _running(publish_detections=True, peer_robots="pode1,pode2")
    try:
        _, markers, truth = _wire(other)
        found, persons = _wire_detections(other)
        peer = other.create_publisher(Odometry, "/pode2/sim/truth", 10)
        persons.publish(_cylinder(0.8, 0.5))
        markers.publish(_boxes())  # 상자 쪽 DELETEALL은 사람 표시를 지우지 않는다

        def latest_with_two():
            truth.publish(_truth(0.4, 0.5, 0.0, 4))
            peer.publish(_truth(1.0, 0.3, math.pi, 4))
            return found and len(found[-1].detections) == 2

        assert _spin_until(executor, latest_with_two)
        assert _kinds(found[-1]) == ["person", "robot"]
        p = found[-1].detections[0].bbox.center.position
        assert (p.x, p.y) == pytest.approx((0.36, 0.0))
    finally:
        _stop(node, other, executor)


def test_a_marker_that_changes_shape_under_the_same_id_is_kept_once():
    from pode_avoidance.vision_stand_in import VisionStandIn
    boxes, cylinders = {}, {}
    cube = _boxes((0.9, 0.5), deleteall=False)
    cube.markers[0].ns = "persons"
    VisionStandIn.on_markers(cube, boxes, cylinders)
    VisionStandIn.on_markers(_cylinder(0.9, 0.5), boxes, cylinders)
    assert list(cylinders) == [("persons", 0)] and boxes == {}
    VisionStandIn.on_markers(cube, boxes, cylinders)
    assert list(boxes) == [("persons", 0)] and cylinders == {}


def _gaps(times):
    return [b - a for a, b in zip(times, times[1:])]


def test_empty_lists_keep_coming_at_the_rate_before_any_pose():
    pytest.importorskip("vision_msgs")
    from vision_msgs.msg import Detection3DArray
    node, other, executor = _running(publish_detections=True)
    try:
        clouds, markers, _ = _wire(other)
        got = []
        other.create_subscription(Detection3DArray, "/pode1/vision/detections",
                                  lambda m: got.append((time.monotonic(), m)), 10)
        markers.publish(_boxes((0.9, 0.5)))
        _spin_until(executor, lambda: False, seconds=1.0)
        assert len(got) >= 12, "20 Hz 1 s면 열 몇 개"
        assert max(_gaps([t for t, _ in got][1:])) <= 0.15
        msgs = [m for _, m in got]
        assert all(m.detections == [] for m in msgs)
        assert all(m.header.frame_id == "base_footprint" for m in msgs)
        assert all(m.header.stamp.sec or m.header.stamp.nanosec for m in msgs), "시각은 비우지 않는다"
        assert clouds == [], "점구름은 자세 없이 내지 않는다(그대로)"
    finally:
        _stop(node, other, executor)


def test_a_pose_dropout_sends_empty_lists_and_detections_come_back_with_the_pose():
    pytest.importorskip("vision_msgs")
    from vision_msgs.msg import Detection3DArray
    node, other, executor = _running(publish_detections=True)
    try:
        _, markers, truth = _wire(other)
        got = []
        other.create_subscription(Detection3DArray, "/pode1/vision/detections",
                                  lambda m: got.append((time.monotonic(), m)), 10)
        markers.publish(_boxes((0.9, 0.5)))
        _spin_until(executor, lambda: len(node.boxes) == 1)

        def with_pose(seconds, sec):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                truth.publish(_truth(0.4, 0.5, 0.0, sec))
                executor.spin_once(timeout_sec=0.01)

        with_pose(0.5, 7)
        assert got and len(got[-1][1].detections) == 1
        drop_from = len(got)
        _spin_until(executor, lambda: False, seconds=0.6)  # 자세 끊김
        dropped = got[drop_from:]
        assert len(dropped) >= 8
        assert all(m.detections == [] for _, m in dropped[1:])
        assert all(m.header.frame_id == "base_footprint" for _, m in dropped)
        back_from = len(got)
        with_pose(0.5, 9)
        back = got[back_from:]
        assert back and len(back[-1][1].detections) == 1
        assert (back[-1][1].header.stamp.sec, back[-1][1].header.stamp.nanosec) == (9, 5)
        times = [t for t, _ in got]
        assert max(_gaps(times[1:])) <= 0.15, "끊김 동안에도 주기대로"
    finally:
        _stop(node, other, executor)
