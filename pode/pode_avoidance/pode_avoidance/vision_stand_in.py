# ---- 시뮬레이션 전용 임시 비전 대역: 상자 표시와 실제 자세로 비전 장애물 점구름을 낸다 ----
# publish_detections가 참이면 같은 판단으로 vision/detections(R10 형식)도 낸다.
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from .vision_cone import (
    OBJECT,
    PERSON,
    ROBOT,
    box_from_marker,
    detections,
    disc_from_marker,
    make_cone,
    pode_box,
    seen_points,
    to_body,
    yaw_of,
)

MARKER_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
FRAMES = ("map", "base_footprint")
MAP_FRAMES = ("map", "/map")
POINT_Z_M = 0.05
FAR_POINT = (1000.0, 1000.0, POINT_Z_M)
DETECTION_FRAME = "base_footprint"


# ---- 노드 ----
class VisionStandIn(Node):
    def __init__(self, **kwargs):
        super().__init__("vision_stand_in", **kwargs)
        declare = self.declare_parameter
        self.robot_id = declare("robot_id", "").value or self.get_namespace().strip("/")
        self.cone = make_cone(float(declare("fov_deg", 70.0).value),
                              float(declare("range_m", 1.0).value))
        self.step_m = float(declare("step_m", 0.02).value)
        self.frame_id = declare("frame_id", "base_footprint").value
        if self.frame_id not in FRAMES:
            raise ValueError(f"frame_id must be one of {FRAMES}, got {self.frame_id!r}")
        markers_topic = declare("markers_topic", "/sim/obstacle_markers").value
        pose_topic = declare("pose_topic", "").value or f"/{self.robot_id}/sim/truth"
        rate_hz = float(declare("rate_hz", 10.0).value)
        if not rate_hz >= 5.0:
            raise ValueError(f"rate_hz must be 5 or more, got {rate_hz!r}")
        on = bool(declare("publish_detections", False).value)
        persons_topic = declare("persons_topic", "/sim/person_markers").value
        peer_robots = declare("peer_robots", "").value
        self.detections_topic = declare("detections_topic", "vision/detections").value
        self.classes = {OBJECT: declare("object_class", OBJECT).value,
                        PERSON: declare("person_class", PERSON).value,
                        ROBOT: declare("robot_class", ROBOT).value}
        self.boxes, self.cylinders = {}, {}
        self.pose = None
        self.stamp = None
        self.fresh = False
        self.create_subscription(MarkerArray, markers_topic,
                                 lambda msg: self.on_markers(msg, self.boxes, self.cylinders),
                                 MARKER_QOS)
        self.create_subscription(Odometry, pose_topic, self.on_pose, qos_profile_sensor_data)
        self.cloud_pub = self.create_publisher(PointCloud2, "vision_obstacles", 5)
        self.detections_pub = None
        if on:
            self._start_detections(persons_topic, peer_robots)
        self.create_timer(1.0 / rate_hz, self.publish)
        self.get_logger().info(f"{self.robot_id}: boxes from {markers_topic}, pose from "
                               f"{pose_topic}, {self.frame_id} frame"
                               + (f", detections on (persons from {persons_topic})" if on else ""))

    # ---- 판단 결과 켬: 사람 표시와 다른 Pode 자세를 더 받는다 ----
    def _start_detections(self, persons_topic: str, peer_robots: str):
        from vision_msgs.msg import Detection3DArray
        self.person_boxes, self.person_cylinders = {}, {}
        self.peers = {}
        self.create_subscription(
            MarkerArray, persons_topic,
            lambda msg: self.on_markers(msg, self.person_boxes, self.person_cylinders),
            MARKER_QOS)
        for name in (n.strip() for n in peer_robots.split(",")):
            if name and name != self.robot_id and name not in self.peers:
                self.peers[name] = None
                self.create_subscription(Odometry, f"/{name}/sim/truth",
                                         lambda msg, n=name: self.on_peer(n, msg),
                                         qos_profile_sensor_data)
        self.detections_pub = self.create_publisher(Detection3DArray, self.detections_topic, 5)

    @staticmethod
    def on_markers(msg: MarkerArray, boxes: dict, cylinders: dict):
        for marker in msg.markers:
            if marker.action == Marker.DELETEALL:
                boxes.clear()
                cylinders.clear()
                continue
            key = (marker.ns, marker.id)
            if marker.action == Marker.DELETE:
                boxes.pop(key, None)
                cylinders.pop(key, None)
                continue
            if marker.header.frame_id not in MAP_FRAMES:
                continue
            p, q, s = marker.pose.position, marker.pose.orientation, marker.scale
            if marker.type == Marker.CUBE:
                cylinders.pop(key, None)  # 같은 id가 모양을 바꾸면 앞 모양은 지운다
                boxes[key] = box_from_marker(p.x, p.y, p.z, q.x, q.y, q.z, q.w, s.x, s.y, s.z)
            elif marker.type == Marker.CYLINDER:
                boxes.pop(key, None)
                cylinders[key] = disc_from_marker(p.x, p.y, s.x)

    def on_pose(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_of(q.x, q.y, q.z, q.w))
        self.stamp = msg.header.stamp
        self.fresh = True

    def on_peer(self, name: str, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.peers[name] = pode_box(p.x, p.y, yaw_of(q.x, q.y, q.z, q.w))

    def publish(self):
        if not self.fresh:
            if self.detections_pub is not None:
                # 자세가 없거나 끊긴 동안에도 빈 판단 결과를 주기대로 낸다
                from vision_msgs.msg import Detection3DArray
                header = Header(stamp=self.get_clock().now().to_msg(), frame_id=DETECTION_FRAME)
                self.detections_pub.publish(Detection3DArray(header=header))
            return
        self.fresh = False
        points = seen_points(list(self.boxes.values()), self.pose, self.cone, self.step_m)
        if self.frame_id != "map":
            points = to_body(points, self.pose)
        points.append(FAR_POINT)
        header = Header(stamp=self.stamp, frame_id=self.frame_id)
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
        if self.detections_pub is not None:
            self.detections_pub.publish(self.judgement())

    # ---- R10 형식: 종류, 점수 1.0, 가장 가까운 표면 점, 크기 0 ----
    def judgement(self):
        from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
        boxes = [*self.boxes.values(), *self.person_boxes.values()]
        persons = [*self.cylinders.values(), *self.person_cylinders.values()]
        robots = [body for body in self.peers.values() if body is not None]
        header = Header(stamp=self.stamp, frame_id=DETECTION_FRAME)
        out = Detection3DArray(header=header)
        for kind, x, y in detections(boxes, persons, robots, self.pose, self.cone, self.step_m):
            det = Detection3D(header=header)
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = self.classes[kind]
            hypothesis.hypothesis.score = 1.0
            det.results.append(hypothesis)
            det.bbox.center.position.x, det.bbox.center.position.y = x, y
            out.detections.append(det)
        return out


# ---- 실행 ----
def main():
    rclpy.init()
    node = VisionStandIn()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
