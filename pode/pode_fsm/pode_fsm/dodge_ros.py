# ---- 사람 회피(person_dodge)의 ROS 입출력: 스캔 · 검출 · AMCL 지도를 받아 규칙에 넣고 속도 명령을 낸다 ----
from __future__ import annotations

import math
from collections import deque

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from pode_fsm.dodge_moves import DodgeParams
from pode_fsm.geometry import quaternion_yaw
from pode_fsm.person_band import WHEELS
from pode_fsm.person_follow import STILL_S
from pode_fsm.person_pilot import PersonPilot, boxes_from_grid
from pode_fsm.person_table import TURN_M, TableCfg

WAIT_S = 0.15  # 찍은 때의 자세가 아직 안 왔으면 이만큼까지 기다린다. 넘으면 버린다


# ---- 파라미터. person_dodge가 거짓이면 아무것도 만들지 않는다 ----
def declare_dodge(node, vision_link: bool) -> DodgeParams:
    on = bool(node.declare_parameter("person_dodge", False).value)
    movers = bool(node.declare_parameter("person_dodge_movers", False).value)  # 카메라가 못 봐도 움직이면 사람으로 본다
    turn_room = bool(node.declare_parameter("person_dodge_turn_room", False).value)  # 피한 자리에 돌 간격을 남긴다
    node.declare_parameter("person_dodge_scan_topic", "scan")
    node.declare_parameter("person_dodge_map_topic", "map_fine")  # AMCL이 읽는 지도
    node.declare_parameter("odom_frame", "odom")
    if on and not vision_link:
        raise ValueError("person_dodge needs vision_link: the camera tells which object is a person")
    for name, given in (("person_dodge_movers", movers), ("person_dodge_turn_room", turn_room)):
        if given and not on:
            raise ValueError(f"{name} needs person_dodge")
    return DodgeParams(enabled=on, movers=movers, turn_room=turn_room)


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class DodgeIO:
    """콜백은 메시지를 놓아두기만 하고, 셈은 제어 박자(feed)가 노드의 잠금 안에서 한다."""

    def __init__(self, node, side, tf, fsm, frames, control_s: float):
        """side: 자주 오는 것을 받는 보조 노드. frames: (map, odom, base)."""
        self._node, self._tf, self._fsm = node, tf, fsm
        self._map, self._odom, self._base = frames
        self._dt = control_s
        self._scans: deque = deque(maxlen=2)
        self._dets: deque = deque(maxlen=4)
        self._lidar = None
        self._new_map = None
        get = node.get_parameter
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        side.create_subscription(LaserScan, node.resolve_topic_name(get("person_dodge_scan_topic").value),
                                 self._on_scan, qos_profile_sensor_data, event_callbacks=quiet)
        side.create_subscription(
            OccupancyGrid, node.resolve_topic_name(get("person_dodge_map_topic").value), self._on_map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            event_callbacks=quiet)
        self._cmd = node.create_publisher(Twist, "cmd_vel", 1)

    def _on_scan(self, msg) -> None:
        self._scans.append(msg)

    def _on_map(self, msg) -> None:
        o = msg.info.origin
        self._new_map = boxes_from_grid(msg.data, msg.info.width, msg.info.height, msg.info.resolution,
                                        o.position.x, o.position.y)

    def on_vision(self, msg, items) -> None:
        """items: vision_msg.read의 답(로봇 기준). 시각은 자리를 잰 스캔의 것, 없으면 묶음의 것."""
        stamps = [d.header.stamp for d in msg.detections if seconds(d.header.stamp) > 0.0]
        self._dets.append((stamps[0] if stamps else msg.header.stamp, [(d.kind, d.x, d.y) for d in items]))

    # ---- 제어 박자마다 tick 앞에: 밀린 스캔과 검출을 찍은 때의 자세로 넣는다 ----
    def feed(self, robots) -> None:
        if self._new_map is not None:
            boxes, self._new_map = self._new_map, None
            if not len(boxes):
                self._node.get_logger().error("person dodge: the map has no occupied cell")
                return
            movers, turn_room = self._fsm.dp.movers, self._fsm.dp.turn_room
            table = TableCfg(wheels=WHEELS, turn_m=TURN_M if turn_room else 0.0)
            self._fsm.pilot = PersonPilot(boxes, self._dt, self._fsm.p.horizon_cap_mps, table, movers=movers, still_s=STILL_S)
            self._node.get_logger().info(f"person dodge on: {len(boxes)} map boxes, cap {self._fsm.pilot.cap:.2f} m/s,"
                                         f" movers {'on' if movers else 'off'}, room to turn {'on' if turn_room else 'off'}")
        pilot = self._fsm.pilot
        if pilot is None:
            return
        t = self._node.get_clock().now().nanoseconds * 1e-9
        pilot.robots = list(robots)
        scan_age = self._scans_in(pilot, t)
        self._dets_in(pilot, t)
        self._fsm.dodge_input(t, self._at(self._odom, self._base, Time()), scan_age)

    def _at(self, parent: str, child: str, when):
        try:
            tf = self._tf.lookup_transform(parent, child, when)
        except TransformException:
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return p.x, p.y, quaternion_yaw(q.x, q.y, q.z, q.w)

    def _due(self, queue: deque, t: float, stamp_of):
        """자세를 찾을 수 있는 것부터 하나씩. 아직 자세가 안 온 새것은 남겨 두고, 오래된 것은 버린다."""
        while queue:
            item = queue.popleft()  # 먼저 꺼낸다: 보는 사이에 콜백이 새것을 넣어 앞의 것을 밀어낼 수 있다
            stamp = stamp_of(item)
            when = Time.from_msg(stamp)
            odom = self._at(self._odom, self._base, when)
            if odom is None and t - seconds(stamp) < WAIT_S:
                if len(queue) < queue.maxlen:
                    queue.appendleft(item)
                return
            if odom is not None:
                yield item, seconds(stamp), when, odom

    def _scans_in(self, pilot, t: float) -> float | None:
        """넣은 가장 새 스캔이 찍힌 지 지난 시간. 하나도 못 넣었으면 None."""
        age = None
        for msg, at, when, odom in self._due(self._scans, t, lambda m: m.header.stamp):
            if self._lidar is None:
                self._lidar = self._at(self._base, msg.header.frame_id, Time())
            here = self._at(self._map, self._base, when)
            if self._lidar is None or here is None:
                continue
            r = [v if msg.range_min <= v <= msg.range_max else math.inf for v in msg.ranges]
            pilot.scan(at, odom, here, r, msg.angle_min, msg.angle_increment, self._lidar)
            age = t - at
        return age

    def _dets_in(self, pilot, t: float) -> None:
        for (_, items), at, _when, odom in self._due(self._dets, t, lambda d: d[0]):
            pilot.det(at, odom, items)

    def drive(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self._cmd.publish(msg)
