#!/usr/bin/env python3
"""Gazebo 판용 검출 대역: 사람 모형의 참 자리로 로봇 한 대의 `vision/detections`를 낸다(시뮬 전용).

Gazebo에는 카메라가 없으므로, 사람 모형(원기둥)과 (켜면) 상자의 참 자리에서 실물 검출 노드(pode_vision detector)와
같은 꼴의 메시지를 만든다. 늦음(`delay_s`), 놓침(`dropout`), 자리 잡음(`noise_std_m`), 시야각(`fov_deg`),
거리(`range_m`)를 섞는다. 자리는 로봇 쪽 가장 가까운 표면 점(실물은 라이다 덩어리의 가장 가까운 점)이다.
시각 규칙은 검출 노드와 같다: 묶음 header.stamp = 영상 시각, 검출마다 header.stamp = 스캔 시각. 대역은 둘 다
판단에 쓴 로봇 참 자세의 시각(그 Odometry의 header.stamp, 비었으면 받은 때)이고, 그 시각 + 늦음에 낸다.
틀은 base_footprint.

    python3 tools/vision_stand_in/person_detections.py --ros-args -r __ns:=/pode1 -p use_sim_time:=true

받는 토픽(파라미터로 바꿈)은 같은 폴더 README.md. 앞 작업 `pode_avoidance/vision_stand_in.py`
(origin/exp/person-model-gz-2026-12-10)의 표시 읽기(MarkerArray CYLINDER · CUBE, map 틀)와 참 자세(sim/truth)를 따랐다.
"""
from __future__ import annotations

import math
import random
import sys
from collections import deque
from dataclasses import dataclass

PERSON = "person"
OBJECT = "object"
FRAME = "base_footprint"


@dataclass(frozen=True)
class StandInParams:
    delay_s: float = 0.2
    dropout: float = 0.15          # 검출 하나하나를 놓칠 확률
    noise_std_m: float = 0.02
    fov_deg: float = 62.0          # 실물 검출 노드 camera_hfov_deg
    range_m: float = 1.0           # 실물 검출 노드 detect_range_m
    seed: int = 0


@dataclass(frozen=True)
class Disc:       # 사람 모형(원기둥)
    x: float
    y: float
    r: float


@dataclass(frozen=True)
class Rect:       # 상자(위에서 본 사각형)
    x: float
    y: float
    yaw: float
    sx: float
    sy: float


def nearest_point(shape, px, py):
    """(px, py)에서 본 shape의 가장 가까운 표면 점(map 틀)."""
    if isinstance(shape, Disc):
        dx, dy = px - shape.x, py - shape.y
        d = math.hypot(dx, dy)
        if d <= shape.r:
            return px, py
        return shape.x + dx / d * shape.r, shape.y + dy / d * shape.r
    c, s = math.cos(shape.yaw), math.sin(shape.yaw)
    lx, ly = c * (px - shape.x) + s * (py - shape.y), -s * (px - shape.x) + c * (py - shape.y)
    qx = min(max(lx, -shape.sx / 2), shape.sx / 2)
    qy = min(max(ly, -shape.sy / 2), shape.sy / 2)
    return shape.x + c * qx - s * qy, shape.y + s * qx + c * qy


def seen(pose, shapes, p: StandInParams, rng: random.Random):
    """pose = 로봇 (x, y, yaw, map 틀), shapes = [(종류, 모양)] → [(종류, x, y)] 로봇 기준. 놓침 · 잡음 포함."""
    x0, y0, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    half = math.radians(p.fov_deg) / 2
    out = []
    for kind, shape in shapes:
        mx, my = nearest_point(shape, x0, y0)
        bx, by = c * (mx - x0) + s * (my - y0), -s * (mx - x0) + c * (my - y0)
        if math.hypot(bx, by) > p.range_m or abs(math.atan2(by, bx)) > half:
            continue
        if rng.random() < p.dropout:
            continue
        out.append((kind, bx + rng.gauss(0.0, p.noise_std_m), by + rng.gauss(0.0, p.noise_std_m)))
    return out


class DelayLine:
    """판단을 만든 때(t)와 함께 두었다가 t + delay_s가 되면 내준다."""

    def __init__(self, delay_s):
        self.delay_s = delay_s
        self.queue = deque()

    def push(self, t, items):
        self.queue.append((t, items))

    def due(self, now):
        out = []
        while self.queue and self.queue[0][0] + self.delay_s <= now + 1e-9:
            out.append(self.queue.popleft())
        return out


def run():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Header
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
    from visualization_msgs.msg import Marker, MarkerArray

    marker_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)   # 검출 노드 OUT_QOS

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    class PersonDetections(Node):
        def __init__(self):
            super().__init__("person_detections")

            def param(name, default):
                return self.declare_parameter(name, default).value

            self.p = StandInParams(**{k: type(v)(param(k, v)) for k, v in vars(StandInParams()).items()})
            pose_topic = param("pose_topic", "sim/truth")
            persons_topic = param("persons_topic", "/sim/person_markers")
            boxes_topic = param("boxes_topic", "")          # 비면 상자는 내지 않음
            self.pose_timeout_s = float(param("pose_timeout_s", 0.5))
            rate_hz = float(param("rate_hz", 10.0))
            self.rng = random.Random(self.p.seed)
            self.line = DelayLine(self.p.delay_s)
            self.shapes = {}                                # (topic, ns, id) → (종류, 모양)
            self.pose = self.pose_at = self.pose_stamp = None
            self.pushed = None                              # 마지막으로 판단을 만든 자세 시각
            self.create_subscription(Odometry, pose_topic, self.on_pose, qos_profile_sensor_data)
            self.create_subscription(MarkerArray, persons_topic,
                                     lambda m: self.on_markers(m, "persons"), marker_qos)
            if boxes_topic:
                self.create_subscription(MarkerArray, boxes_topic,
                                         lambda m: self.on_markers(m, "boxes"), marker_qos)
            self.pub = self.create_publisher(Detection3DArray, "vision/detections", out_qos)
            self.create_timer(1.0 / rate_hz, self.tick)
            self.get_logger().info(
                f"pose {pose_topic}, persons {persons_topic}, boxes {boxes_topic or 'off'}, "
                f"delay {self.p.delay_s}s dropout {self.p.dropout} noise {self.p.noise_std_m}m "
                f"fov {self.p.fov_deg}deg range {self.p.range_m}m")

        def now(self):
            t = self.get_clock().now().nanoseconds
            return t * 1e-9

        def on_pose(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.pose, self.pose_at = (p.x, p.y, yaw_of(q)), self.now()
            s = msg.header.stamp
            self.pose_msg_stamp = s if (s.sec or s.nanosec) else self.get_clock().now().to_msg()
            self.pose_stamp = self.pose_msg_stamp.sec + self.pose_msg_stamp.nanosec * 1e-9

        def on_markers(self, msg, source):
            for m in msg.markers:
                if m.action == Marker.DELETEALL:
                    self.shapes = {k: v for k, v in self.shapes.items() if k[0] != source}
                    continue
                key = (source, m.ns, m.id)
                if m.action == Marker.DELETE or m.header.frame_id not in ("map", "/map"):
                    self.shapes.pop(key, None)
                    continue
                pos, q = m.pose.position, m.pose.orientation
                if m.type == Marker.CYLINDER:
                    self.shapes[key] = (PERSON if source == "persons" else OBJECT,
                                        Disc(pos.x, pos.y, m.scale.x / 2))
                elif m.type == Marker.CUBE:
                    self.shapes[key] = (OBJECT, Rect(pos.x, pos.y, yaw_of(q), m.scale.x, m.scale.y))

        def tick(self):
            now = self.now()
            # 판단 시각은 그 자세를 잰 시각(받는 쪽이 그 시각의 TF로 옮김). 같은 자세로 두 번 만들지 않는다
            if (self.pose is not None and now - self.pose_at <= self.pose_timeout_s
                    and self.pose_stamp != self.pushed):
                self.pushed = self.pose_stamp
                self.line.push(self.pose_stamp, (self.pose_msg_stamp, seen(
                    self.pose, list(self.shapes.values()), self.p, self.rng)))
            for _, (stamp, items) in self.line.due(now):
                self.pub.publish(message(stamp, items))

    def message(stamp, items):
        header = Header(stamp=stamp, frame_id=FRAME)
        out = Detection3DArray(header=header)
        for kind, x, y in items:
            d = Detection3D(header=Header(stamp=stamp, frame_id=FRAME))
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = kind, 1.0
            d.results.append(h)
            d.bbox.center.position.x, d.bbox.center.position.y = float(x), float(y)
            out.detections.append(d)
        return out

    rclpy.init()
    node = PersonDetections()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(run())
