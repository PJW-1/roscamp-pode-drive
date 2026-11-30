#!/usr/bin/env python3
"""실물 bag의 odom·tf 구간을 지금 시각으로 다시 찍어 되풀이 발행하고, 가짜 Nav2 서버와 local costmap을 띄운다.

pode_fsm이 실물에서 받던 입력을 PC에서 재현하려는 것이다. 발행 쪽 CPU는 재지 않는다.
사용: replay_inputs.py <bag> --ns pode2 --start-s 60 --len-s 90 [--condition legacy|stop|drive|drive_nofb]

조건(11-27 더함):
- legacy: 11-25 그대로. bag의 변환 값을 그대로 내고, 관제 흉내와 goal이 없다.
- stop: bag의 메시지 시각·개수는 그대로 두고 odom→base_footprint와 odom 값만 가짜 자세로 바꾼다
  (map→odom은 단위 변환). 관제 흉내(heartbeat 2 Hz, robots 5 Hz)를 낸다. goal은 없다.
- drive: stop에 더해 관제 흉내가 pode_fsm에 move_to(긴 사각 고리 경로)를 보낸다. 가짜 follow_path가
  goal을 받아 가짜 자세를 경로를 따라 움직이고 피드백을 20 Hz로 낸다.
- drive_nofb: drive와 같되 follow_path 피드백을 내지 않는다(주행 증가분 나누기용).
"""
import argparse
import math
import threading
import time

import rclpy
import rosbag2_py
from fleet_interfaces.action import MoveTo
from fleet_interfaces.msg import RobotState, RobotStatus, RobotStatusArray
from geometry_msgs.msg import Pose, Pose2D
from nav2_msgs.action import BackUp, FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

CONDITIONS = ("legacy", "stop", "drive", "drive_nofb")
# ---- 가짜 주행 값: 속도, 사각 고리 크기와 바퀴 수, 관제 주기 ----
SPEED_MPS = 0.15
LOOP_W_M, LOOP_H_M, LOOPS = 1.0, 0.8, 15
START = (1.0, 1.0, 0.0)
HEARTBEAT_HZ, ROBOTS_HZ = 2.0, 5.0
ARMS = ("arm_left", "arm_right", "arm_ship")


def load(bag, ns, start_s, len_s):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    topics = {f"/{ns}/odom": Odometry, f"/{ns}/tf": TFMessage, f"/{ns}/tf_static": TFMessage}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    msgs, static, t0 = [], None, None
    while r.has_next():
        topic, data, t = r.read_next()
        m = deserialize_message(data, topics[topic])
        if topic.endswith("tf_static"):
            static = m
            continue
        t0 = t0 or t
        rel = (t - t0) * 1e-9 - start_s
        if rel < 0:
            continue
        if rel > len_s:
            break
        msgs.append((rel, topic, m))
    return msgs, static


# ---- 가짜 자세: follow_path가 움직이고 TF·odom 재현이 읽는다 ----
class SimPose:
    def __init__(self, start):
        self.lock = threading.Lock()
        self.x, self.y, self.yaw = start
        self.v = 0.0

    def get(self):
        with self.lock:
            return self.x, self.y, self.yaw, self.v


def loop_path(x0, y0):
    corners = [(x0 + LOOP_W_M, y0), (x0 + LOOP_W_M, y0 + LOOP_H_M), (x0, y0 + LOOP_H_M), (x0, y0)]
    return [(x0, y0)] + corners * LOOPS


class Inputs(Node):
    def __init__(self, ns, msgs, static, costmap_hz, condition, sim, feedback_hz):
        super().__init__("replay_inputs", namespace=ns)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.tf = self.create_publisher(TFMessage, "tf", 100)
        self.tf_static = self.create_publisher(TFMessage, "tf_static", latched)
        self.costmap = self.create_publisher(
            OccupancyGrid, "local_costmap/costmap",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.msgs, self.static = msgs, static
        self.sim = sim if condition != "legacy" else None
        self.feedback_hz = feedback_hz
        self.follow_goals = 0
        group = ReentrantCallbackGroup()
        if condition in ("drive", "drive_nofb"):
            self._current = None
            self._lock = threading.Lock()
            ActionServer(self, FollowPath, "follow_path", execute_callback=self._follow,
                         goal_callback=lambda _g: GoalResponse.ACCEPT,
                         cancel_callback=lambda _h: CancelResponse.ACCEPT,
                         handle_accepted_callback=self._accepted, callback_group=group)
        else:
            # 가짜 Nav2: 서버만 있고 goal은 오지 않는다(실물 정지 측정 때 pode_fsm에는 goal이 없었다)
            ActionServer(self, FollowPath, "follow_path", lambda h: FollowPath.Result())
        for kind, name in ((BackUp, "backup"), (NavigateToPose, "navigate_to_pose")):
            ActionServer(self, kind, name, lambda h, k=kind: k.Result())
        self.create_service(ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap",
                            lambda _q, s: s)
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = "odom"
        self.grid.info.resolution = 0.025
        self.grid.info.width = self.grid.info.height = 120
        self.grid.data = [0] * (120 * 120)
        self.create_timer(1.0 / costmap_hz, self._pub_grid)

    def _pub_grid(self):
        self.grid.header.stamp = self.get_clock().now().to_msg()
        self.costmap.publish(self.grid)

    # ---- 가짜 follow_path: 새 goal이 옛 goal을 끝내고, 경로를 따라 자세를 옮긴다 ----
    def _accepted(self, handle):
        with self._lock:
            self._current = handle
            self.follow_goals += 1
        print(f"follow_path goal {self.follow_goals} "
              f"({len(handle.request.path.poses)} poses)", flush=True)
        handle.execute()

    def _follow(self, handle):
        pts = [(p.pose.position.x, p.pose.position.y) for p in handle.request.path.poses]
        i, dt = 0, 0.05
        period = 1.0 / self.feedback_hz if self.feedback_hz > 0 else math.inf
        last_fb = 0.0
        nxt = time.monotonic()
        while rclpy.ok():
            with self._lock:
                preempted = self._current is not handle
            if preempted:
                handle.abort()
                return FollowPath.Result()
            if handle.is_cancel_requested:
                with self.sim.lock:
                    self.sim.v = 0.0
                handle.canceled()
                return FollowPath.Result()
            budget = SPEED_MPS * dt
            with self.sim.lock:
                while budget > 0 and i < len(pts):
                    tx, ty = pts[i]
                    d = math.hypot(tx - self.sim.x, ty - self.sim.y)
                    if d <= budget:
                        self.sim.x, self.sim.y = tx, ty
                        budget -= d
                        i += 1
                    else:
                        self.sim.yaw = math.atan2(ty - self.sim.y, tx - self.sim.x)
                        f = budget / d
                        self.sim.x += f * (tx - self.sim.x)
                        self.sim.y += f * (ty - self.sim.y)
                        budget = 0.0
                self.sim.v = SPEED_MPS if i < len(pts) else 0.0
                x, y = self.sim.x, self.sim.y
            if i >= len(pts):
                handle.succeed()
                return FollowPath.Result()
            now = time.monotonic()
            if now - last_fb >= period - 1e-3:
                last_fb = now
                fb = FollowPath.Feedback()
                fb.distance_to_goal = float(math.hypot(pts[-1][0] - x, pts[-1][1] - y))
                fb.speed = SPEED_MPS
                handle.publish_feedback(fb)
            nxt += dt
            time.sleep(max(0.0, nxt - time.monotonic()))
        handle.abort()
        return FollowPath.Result()

    # ---- bag의 변환 값을 가짜 자세로 바꾼다(메시지 시각·개수는 bag 그대로) ----
    def _fake(self, topic, m):
        x, y, yaw, v = self.sim.get()
        if topic.endswith("odom"):
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.twist.twist.linear.x, m.twist.twist.angular.z = v, 0.0
            return
        for t in m.transforms:
            if t.child_frame_id == "base_footprint":
                t.transform.translation.x, t.transform.translation.y = x, y
                t.transform.rotation.z = math.sin(yaw / 2)
                t.transform.rotation.w = math.cos(yaw / 2)
                t.transform.rotation.x = t.transform.rotation.y = 0.0
            elif t.child_frame_id == "odom":
                t.transform.translation.x = t.transform.translation.y = 0.0
                t.transform.translation.z = 0.0
                t.transform.rotation.x = t.transform.rotation.y = t.transform.rotation.z = 0.0
                t.transform.rotation.w = 1.0

    def run(self, alive):
        now = self.get_clock().now().to_msg()
        for t in self.static.transforms:
            t.header.stamp = now
        self.tf_static.publish(self.static)
        while alive():
            start = time.monotonic()
            for rel, topic, m in self.msgs:
                delay = start + rel - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                if not alive():
                    return
                if self.sim is not None:
                    self._fake(topic, m)
                stamp = self.get_clock().now().to_msg()
                if topic.endswith("odom"):
                    m.header.stamp = stamp
                    self.odom.publish(m)
                else:
                    for t in m.transforms:
                        t.header.stamp = stamp
                    self.tf.publish(m)


# ---- 관제 흉내: heartbeat, robots 상태, (drive) move_to 고리 경로 ----
class Fleet(Node):
    def __init__(self, ns, sim, drive):
        super().__init__("replay_fleet")
        from pode_fsm.contract import default_contract_path, load_contract, to_ros_qos
        c = load_contract(default_contract_path())
        self.ns, self.sim, self.drive = ns, sim, drive
        self.state = ""
        self.sent = 0
        self._busy = False
        self._beat = self.create_publisher(Header, c.name("heartbeat"),
                                           to_ros_qos(c.qos("heartbeat")))
        self._robots = self.create_publisher(RobotStatusArray, c.name("robots"),
                                             to_ros_qos(c.qos("robots")))
        self.create_subscription(RobotState, c.name("robot_state", pode=ns), self._on_state,
                                 to_ros_qos(c.qos("robot_state")))
        self._move = ActionClient(self, MoveTo, c.name("move_to", pode=ns))
        self.create_timer(1.0 / HEARTBEAT_HZ,
                          lambda: self._beat.publish(Header(frame_id="fleet_manager")))
        self.create_timer(1.0 / ROBOTS_HZ, self._pub_robots)
        self.create_timer(0.5, self._maybe_send)

    def _on_state(self, msg):
        self.state = msg.state

    def _pub_robots(self):
        x, y, yaw, _ = self.sim.get()
        rows = []
        for k, name in enumerate(("pode1", "pode2", "pode3")):
            here = name == self.ns
            rows.append(RobotStatus(robot_id=name, fsm_state=self.state if here else "IDLE",
                                    kind=RobotStatus.KIND_POD, lock=True, mode="AUTO",
                                    battery=80.0, x=x if here else 0.3 + 0.3 * k,
                                    y=y if here else 0.2, yaw=yaw if here else 0.0))
        rows += [RobotStatus(robot_id=a, kind=RobotStatus.KIND_ARM, lock=True, mode="AUTO")
                 for a in ARMS]
        self._robots.publish(RobotStatusArray(robots=rows, stamp=self.get_clock().now().to_msg()))

    def _maybe_send(self):
        if not self.drive or self._busy or self.state != RobotState.STATE_IDLE:
            return
        if not self._move.server_is_ready():
            return
        x, y, _, _ = self.sim.get()
        pts = loop_path(x, y)
        (ax, ay), (bx, by) = pts[-2], pts[-1]
        goal = MoveTo.Goal(target_id="LOOP",
                           target_pose=Pose2D(x=bx, y=by, theta=math.atan2(by - ay, bx - ax)))
        for px, py in pts:
            p = Pose()
            p.position.x, p.position.y = px, py
            goal.path.append(p)
        self._busy = True
        self.sent += 1
        print(f"move_to {self.sent} sent from ({x:.2f}, {y:.2f})", flush=True)
        self._move.send_goal_async(goal).add_done_callback(self._on_answer)

    def _on_answer(self, fut):
        handle = fut.result()
        if not handle.accepted:
            print("move_to rejected", flush=True)
            self._busy = False
            return
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        r = fut.result().result
        print(f"move_to ended success={r.success} reason={r.reason}", flush=True)
        self._busy = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--ns", default="pode2")
    ap.add_argument("--start-s", type=float, default=60.0)
    ap.add_argument("--len-s", type=float, default=90.0)
    ap.add_argument("--costmap-hz", type=float, default=2.0)
    ap.add_argument("--condition", choices=CONDITIONS, default="legacy")
    ap.add_argument("--feedback-hz", type=float, default=20.0)
    args = ap.parse_args()
    msgs, static = load(args.bag, args.ns, args.start_s, args.len_s)
    print(f"loaded {len(msgs)} messages over {args.len_s} s, condition {args.condition}",
          flush=True)
    rclpy.init()
    sim = SimPose(START)
    fb = 0.0 if args.condition == "drive_nofb" else args.feedback_hz
    nodes = [Inputs(args.ns, msgs, static, args.costmap_hz, args.condition, sim, fb)]
    if args.condition != "legacy":
        nodes.append(Fleet(args.ns, sim, args.condition.startswith("drive")))
    ex = MultiThreadedExecutor(num_threads=4)
    for n in nodes:
        ex.add_node(n)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        nodes[0].run(rclpy.ok)
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
