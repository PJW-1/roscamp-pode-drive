# ---- 사람 모형 판단의 ROS 쪽: 파라미터, 비전 감지 · Nav2 길 입력, 우회 길 계산 액션 ----
from __future__ import annotations

import math
import time

from pode_fsm.geometry import quaternion_yaw, yaw_quaternion
from pode_fsm.person_watch import PersonParams, Seen, kind_of, parse_zones

# ---- ROS 파라미터 이름 ----
_FLOAT = ("wait_s", "cart_settle_s", "stop_m", "corridor_m", "plan_bend_m", "clear_s", "stale_s",
          "score_min", "rejoin_m", "detour_max_m", "retry_s", "plan_timeout_s", "plan_fresh_s",
          "leave_defer_s", "leave_mps")
UNUSED_LOG_S = 5.0  # 비전을 못 쓴 횟수를 남기는 가장 짧은 간격
_WORDS = {"classes": "person_classes", "cart_classes": "cart_classes",
          "lost_classes": "lost_classes", "no_detour_prefixes": "no_detour_prefixes"}


def _words(text: str) -> tuple[str, ...]:
    return tuple(w for w in text.replace(",", " ").split() if w)


# 모두 person_ 접두로 선언한다. person_watch가 거짓이면 아무것도 구독하지 않는다
def declare_person_params(node) -> tuple[PersonParams, dict[str, str]]:
    d = PersonParams()
    declare = node.declare_parameter
    on = bool(declare("person_watch", d.enabled).value)
    values = {name: float(declare(f"person_{name}", float(getattr(d, name))).value)
              for name in _FLOAT}
    words = {field: _words(declare(f"person_{key}", " ".join(getattr(d, field))).value)
             for key, field in _WORDS.items()}
    tries = int(declare("person_detour_tries", d.detour_tries).value)
    straight = bool(declare("person_resume_straight", d.resume_straight).value)
    cut_lidar = bool(declare("person_cut_lidar_resume", d.cut_lidar_resume).value)
    controller = str(declare("person_detour_controller_id", d.detour_controller).value)
    zones = parse_zones(declare("person_detour_zones", "").value)
    names = {"vision": declare("person_vision_topic", "vision/detections").value,
             "plan": declare("person_plan_topic", "plan").value,
             "planner": declare("person_planner_action", "compute_path_to_pose").value,
             "planner_id": declare("person_planner_id", "GridBased").value}
    return (PersonParams(enabled=on, detour_tries=tries, zones=zones,
                         detour_controller=controller, resume_straight=straight,
                         cut_lidar_resume=cut_lidar, **values, **words), names)


# ---- 비전 감지와 Nav2 길을 받아 상태 기계에 넣는다 ----
class PersonInputs:
    def __init__(self, owner, params: PersonParams, names: dict[str, str], fsm, lock, tf,
                 map_frame: str, client_node=None):
        from nav_msgs.msg import Path
        from rclpy.action import ActionClient
        from vision_msgs.msg import Detection3DArray

        from nav2_msgs.action import ComputePathToPose
        self._owner, self.p, self._fsm, self._lock = owner, params, fsm, lock
        self._tf, self._map = tf, map_frame
        self._names = names
        self._warned: set[str] = set()
        self._pending = None  # 감지 시각의 TF가 아직 없어 기다리는 메시지
        # 비전을 못 쓴 감지 수: TF 늦음으로 버림, TF를 기다리다 다음 감지에 덮임, 틀을 못 풂
        self.unused = {"tf_late": 0, "replaced": 0, "no_tf": 0}
        self._logged, self._logged_at, self._now = dict(self.unused), None, time.monotonic
        owner.create_subscription(Detection3DArray, names["vision"], self._on_vision, 5)
        owner.create_subscription(Path, names["plan"], self._on_plan, 1)
        side = client_node or owner
        self._action = ComputePathToPose
        self._client = ActionClient(side, ComputePathToPose,
                                    owner.resolve_topic_name(names["planner"]))
        self.on_plan_result = None  # (seq, 점 목록) -> None, 노드가 넣는다

    # 감지 시각의 TF로 옮긴다(최신 TF를 쓰면 도는 동안 물체 자리가 돈다)
    # 아직 없으면 None, 못 풀면 False
    def _to_map(self, header):
        from rclpy.time import Time
        from tf2_ros import ExtrapolationException, TransformException
        frame = header.frame_id
        if not frame or frame == self._map:
            return (0.0, 0.0, 0.0)
        stamp = Time.from_msg(header.stamp)
        try:
            tf = self._tf.lookup_transform(self._map, frame, stamp)
        except ExtrapolationException:
            return None
        except TransformException:
            if frame not in self._warned:
                self._warned.add(frame)
                self._owner.get_logger().warn(f"person watch: no transform {self._map} <- {frame}")
            return False
        q, t = tf.transform.rotation, tf.transform.translation
        return (t.x, t.y, quaternion_yaw(q.x, q.y, q.z, q.w))

    # 받기와 tick이 겹쳐도 새 감지를 잃지 않게 잠금 안에서 바꾼다
    def _on_vision(self, msg) -> None:
        with self._lock:
            if self._pending is not None:
                self._count("replaced")
            self._pending = msg
            self._poll()

    def _count(self, cause: str) -> None:
        self.unused[cause] += 1
        self._flush()

    # 바뀐 횟수를 UNUSED_LOG_S에 한 번까지 남긴다. tick마다 불러 마지막 횟수도 남긴다
    def _flush(self) -> None:
        if self.unused == self._logged:
            return
        now = self._now()
        if self._logged_at is not None and now - self._logged_at < UNUSED_LOG_S:
            return
        u = self.unused
        self._owner.get_logger().info(
            f"person watch: vision unused tf_late={u['tf_late']} replaced={u['replaced']} "
            f"no_tf={u['no_tf']} (lidar only meanwhile)")
        self._logged, self._logged_at = dict(u), now

    # 노드 tick마다도 부른다: 기다리던 메시지의 TF가 왔으면 넣는다
    def poll(self) -> None:
        with self._lock:
            self._poll()

    def _poll(self) -> None:
        from rclpy.time import Time
        self._flush()
        msg = self._pending
        if msg is None:
            return
        found, lost = [], False
        for det in msg.detections:
            if not det.results:
                continue
            best = max(det.results, key=lambda r: r.hypothesis.score)
            name = best.hypothesis.class_id
            if name in self.p.lost_classes:
                lost = True
                continue
            kind = kind_of(name, self.p)
            if kind is None or best.hypothesis.score < self.p.score_min:
                continue
            found.append((kind, det.bbox.center.position.x, det.bbox.center.position.y))
        items = []
        if found and not lost:
            tf = self._to_map(msg.header)
            if tf is None:
                age = (self._owner.get_clock().now().nanoseconds
                       - Time.from_msg(msg.header.stamp).nanoseconds) * 1e-9
                if age <= self.p.stale_s:
                    return  # TF를 더 기다린다
            if not tf:
                self._count("tf_late" if tf is None else "no_tf")
                self._pending = None
                return  # 넣지 않는다: stale_s 뒤 끊김으로 본다
            tx, ty, yaw = tf
            c, s = math.cos(yaw), math.sin(yaw)
            items = [Seen(k, tx + c * px - s * py, ty + s * px + c * py) for k, px, py in found]
        self._pending = None
        self._fsm.see(time.monotonic(), items, lost)

    def _on_plan(self, msg) -> None:
        if msg.header.frame_id and msg.header.frame_id != self._map:
            return
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with self._lock:
            self._fsm.nav_plan(time.monotonic(), points)

    # ---- 우회 길 계산: 답이 없으면 빈 길로 알린다 ----
    def ask(self, seq: int, start, goal) -> bool:
        if not self._client.server_is_ready():
            return False
        g = self._action.Goal(planner_id=self._names["planner_id"], use_start=True)
        stamp = self._owner.get_clock().now().to_msg()
        for ps, (x, y, yaw) in ((g.start, start), (g.goal, goal)):
            ps.header.frame_id, ps.header.stamp = self._map, stamp
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            _, _, qz, qw = yaw_quaternion(float(yaw))
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
        future = self._client.send_goal_async(g)
        future.add_done_callback(lambda f: self._accepted(seq, f))
        return True

    def _accepted(self, seq: int, future) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self._answer(seq, [])
            return
        handle.get_result_async().add_done_callback(lambda f: self._done(seq, f))

    def _done(self, seq: int, future) -> None:
        res = future.result()
        path = res.result.path if res is not None else None
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses] if path else []
        self._answer(seq, points)

    def _answer(self, seq: int, points) -> None:
        if self.on_plan_result is not None:
            self.on_plan_result(seq, points)
