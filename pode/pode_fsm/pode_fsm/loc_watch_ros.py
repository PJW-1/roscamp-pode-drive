# ---- 달리는 중 위치 잃음 확인(loc_watch)의 ROS 쪽: 자기 스레드에서 1초마다 스캔 하나를 지도와 맞대어 본다 ----
from __future__ import annotations

import math
import threading
import time
from collections import deque

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from pode_fsm.geometry import quaternion_yaw
from pode_fsm.loc_trust import WallMap, laser_pose
from pode_fsm.loc_watch import LocWatch, WallGrid, WatchParams, compare

LOOK_PERIOD_S = 1.0  # 이만큼마다 한 번 잰다
SCAN_FRESH_S = 1.0  # 이보다 오래된 스캔은 쓰지 않는다
STATUS_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RUNNING = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


def declare_loc_watch(node) -> WatchParams | None:
    """loc_watch가 거짓이면(기본) None. 스캔 · 지도 토픽은 시작 자리 확인(loc_trust_*)과 같은 것을 쓴다."""
    return WatchParams() if node.declare_parameter("loc_watch", False).value else None


class LocWatchIO:
    """report(잃었는지, 바뀐 글): 잰 때마다 부른다. 바뀌지 않았으면 글은 빈 문자열."""

    def __init__(self, node, side, tf, frames, params: WatchParams, ready, driving, dock: str, report):
        """side: 이 일만 하는 보조 노드. frames: (map, base). ready(): 자세를 믿고 달려도 되는 때인지.
        driving(): pode_fsm이 목표를 몰고 있는지. dock: 도킹 액션 이름."""
        self._node, self._tf = node, tf
        self._map, self._base = frames
        self.watch = LocWatch(params)
        self._ready, self._driving, self._report = ready, driving, report
        self._docking = False
        self._thread = 0  # 이 확인이 도는 스레드 번호(cpu_log.py의 tid)
        self._scans: deque = deque(maxlen=4)
        self._grid: WallGrid | None = None
        self._mount = None
        get = node.get_parameter
        quiet = SubscriptionEventCallbacks(use_default_callbacks=False)
        side.create_subscription(LaserScan, node.resolve_topic_name(get("loc_trust_scan_topic").value),
                                 self._on_scan, qos_profile_sensor_data, event_callbacks=quiet)
        side.create_subscription(
            OccupancyGrid, node.resolve_topic_name(get("loc_trust_map_topic").value), self._on_map, STATUS_QOS,
            event_callbacks=quiet)
        side.create_subscription(GoalStatusArray, f"{dock}/_action/status", self._on_dock,
                                 STATUS_QOS, event_callbacks=quiet)
        side.create_timer(LOOK_PERIOD_S, self._look, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._say(f"pose watch on: stops when {params.lost_ratio:.2f} or more of the beams go through"
                  f" the map walls for {params.hold_s:.1f} s")

    def _say(self, text: str) -> None:
        self._node.get_logger().info(text)

    def _on_scan(self, msg) -> None:
        self._scans.append(msg)

    def _on_dock(self, msg) -> None:
        self._docking = any(s.status in RUNNING for s in msg.status_list)

    def _on_map(self, msg) -> None:
        q, info = msg.info.origin.orientation, msg.info
        if abs(quaternion_yaw(q.x, q.y, q.z, q.w)) > 1e-6:
            self._node.get_logger().error("pose watch: a rotated map origin is not supported, the pose is not watched")
            return
        self._grid = WallGrid(WallMap.from_occupancy(info.width, info.height, info.resolution, info.origin.position.x,
                                                     info.origin.position.y, msg.data))

    def _at(self, parent: str, child: str, when):
        try:
            tf = self._tf.lookup_transform(parent, child, when)
        except TransformException:
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return p.x, p.y, quaternion_yaw(q.x, q.y, q.z, q.w)

    def _look(self) -> None:
        # 도킹은 다른 노드(pode_dock)가 마커를 보고 몬다: 끝날 때까지 새로 재지 않는다
        if not self._ready() or (self._docking and not self._driving() and not self.watch.lost):
            self._report(self.watch.lost, "")
            return
        seen, here = self._see()
        if seen is not None and not self._thread:  # 처음 잰 뒤에 적는다: 지도 · 스캔이 없어 못 재면 이 줄이 없다
            self._thread = threading.get_native_id()
            self._say(f"pose watch thread {self._thread}")
        changed = self.watch.step(time.monotonic(), seen, here)
        self._report(self.watch.lost, self.watch.note if changed else "")

    def _see(self):
        """찍은 때의 자세를 아는 가장 새 스캔으로 잰 (compare의 답, 로봇 자세). 못 재면 (None, None)."""
        now = self._node.get_clock().now()
        for msg in reversed(list(self._scans)):
            when = Time.from_msg(msg.header.stamp)
            if self._grid is None or (now - when).nanoseconds * 1e-9 > SCAN_FRESH_S:
                break
            here = self._at(self._map, self._base, when)
            if self._mount is None:
                self._mount = self._at(self._base, msg.header.frame_id, Time())
            if here is None or self._mount is None or not all(math.isfinite(v) for v in here):
                continue
            return compare(self._grid, laser_pose(here, self._mount), msg.ranges, msg.angle_min,
                           msg.angle_increment, msg.range_min, msg.range_max, self.watch.p), here
        return None, None
