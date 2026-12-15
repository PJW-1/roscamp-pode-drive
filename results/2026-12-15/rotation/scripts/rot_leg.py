#!/usr/bin/env python3
"""회전 넘김 시험(12-15) 다리 하나 보내기: 고정 길(FollowPath) · Nav2 goal(NavigateToPose) · controller 고르기.

  rot_leg.py --ns pode3 --csv legs.csv --name a_q2 nav 1.66 0.15 0
  rot_leg.py --ns pode3 --csv legs.csv --name a_e3 follow "0.64,0.103;0.64,0.24" 90 --checker free_heading_goal_checker
  rot_leg.py --ns pode3 select FollowPathGoal

고정 길은 pode_fsm과 같은 모양으로 만든다(core._send_rest: joined_rest 반지름 0.10 · 이음 0.02 / 3.0, 5 cm 간격).
결과 줄: name,kind,controller,t0,t1,secs,status,x0,y0,yaw0_deg (시작 자세는 tf map → base_footprint).
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import Path as PathMsg
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "pode" / "pode_fsm"))
from pode_fsm.geometry import Polyline, joined_rest, poses_along  # noqa: E402

# pode_fsm params.py 기본값과 같다
TURN_RADIUS_M, JOIN_MIN_OFF_M, JOIN_SLOPE, STEP_M = 0.10, 0.02, 3.0, 0.05
STATUS = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
          GoalStatus.STATUS_CANCELED: "CANCELED"}


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def pose_msg(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = quat(yaw)
    return p


def fixed_path(points, final_yaw, here):
    """pode_fsm이 고정 길 조각을 Nav2 길로 바꾸는 것과 같게(출발 자리에서 이음)."""
    route = Polyline(points)
    s, _ = route.project(here[:2])
    rest, _, _ = joined_rest(route, s, TURN_RADIUS_M, here, JOIN_MIN_OFF_M, JOIN_SLOPE)
    return poses_along(rest, final_yaw, STEP_M)


class Leg:
    def __init__(self, ns):
        self.node = rclpy.create_node("rot_leg")
        self.ns = ns
        self.amcl = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(PoseWithCovarianceStamped, f"/{ns}/amcl_pose", self._on_amcl, latched)
        # 자세는 tf(map → base_footprint)로 읽는다. amcl_pose는 움직여야 새로 나와 늦다
        self.tf = Buffer()
        self.node.create_subscription(TFMessage, f"/{ns}/tf", lambda m: self._on_tf(m, False), 50)
        static = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(TFMessage, f"/{ns}/tf_static", lambda m: self._on_tf(m, True), static)
        self.sel = self.node.create_publisher(String, f"/{ns}/controller_selector", latched)

    def _on_amcl(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _on_tf(self, msg, static):
        for t in msg.transforms:
            if static:
                self.tf.set_transform_static(t, "rot_leg")
            else:
                self.tf.set_transform(t, "rot_leg")

    def tf_pose(self, secs=10.0):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            try:
                t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            except Exception:  # noqa: BLE001 - 아직 tf가 덜 옴
                continue
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return (t.transform.translation.x, t.transform.translation.y, yaw)
        raise RuntimeError(f"no tf map -> base_footprint on /{self.ns}/tf in {secs} s")

    def spin_for(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_amcl(self, secs=10.0):
        end = time.monotonic() + secs
        while self.amcl is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.amcl is None:
            raise RuntimeError(f"no /{self.ns}/amcl_pose in {secs} s")
        return self.amcl

    def select(self, name):
        self.sel.publish(String(data=name))
        self.spin_for(1.5)  # 받는 쪽이 붙을 시간

    def run(self, action, goal, timeout_s):
        cli = ActionClient(self.node, action, f"/{self.ns}/{'follow_path' if action is FollowPath else 'navigate_to_pose'}")
        if not cli.wait_for_server(timeout_sec=10.0):
            return "NO_SERVER"
        fut = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
        h = fut.result()
        if h is None or not h.accepted:
            return "REJECTED"
        res = h.get_result_async()
        end = time.monotonic() + timeout_s
        try:
            while not res.done() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
        except KeyboardInterrupt:
            h.cancel_goal_async()
            self.spin_for(1.0)
            raise
        if not res.done():
            h.cancel_goal_async()
            self.spin_for(2.0)
            return "TIMEOUT"
        return STATUS.get(res.result().status, f"STATUS_{res.result().status}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", required=True)
    ap.add_argument("--csv")
    ap.add_argument("--name", default="-")
    ap.add_argument("--timeout", type=float, default=120.0)
    sub = ap.add_subparsers(dest="kind", required=True)
    n = sub.add_parser("nav")
    n.add_argument("x", type=float)
    n.add_argument("y", type=float)
    n.add_argument("yaw_deg", type=float)
    f = sub.add_parser("follow")
    f.add_argument("points", help='"x,y;x,y;..."')
    f.add_argument("yaw_deg", type=float, help="끝 방향")
    f.add_argument("--controller", default="FollowPath")
    f.add_argument("--checker", default="general_goal_checker")
    s = sub.add_parser("select")
    s.add_argument("controller")
    sub.add_parser("pose", help="지금 AMCL 자세(x y yaw 라디안) 한 줄")
    a = ap.parse_args(argv)

    rclpy.init()
    leg = Leg(a.ns)
    try:
        if a.kind == "select":
            leg.select(a.controller)
            print(f"controller_selector <- {a.controller}")
            return 0
        here = leg.tf_pose()
        if a.kind == "pose":
            print(f"{here[0]:.3f} {here[1]:.3f} {here[2]:.4f}")
            return 0
        if a.kind == "nav":
            goal = NavigateToPose.Goal(pose=pose_msg(a.x, a.y, math.radians(a.yaw_deg)))
            action, ctl = NavigateToPose, "(BT)"
        else:
            pts = [tuple(float(v) for v in p.split(",")) for p in a.points.split(";")]
            path = PathMsg()
            path.header.frame_id = "map"
            path.poses = [pose_msg(x, y, yaw) for x, y, yaw in fixed_path(pts, math.radians(a.yaw_deg), here)]
            goal = FollowPath.Goal(path=path, controller_id=a.controller, goal_checker_id=a.checker)
            action, ctl = FollowPath, a.controller
        t0 = time.time()
        st = leg.run(action, goal, a.timeout)
        t1 = time.time()
        line = (f"{a.name},{a.kind},{ctl},{t0:.3f},{t1:.3f},{t1 - t0:.1f},{st},"
                f"{here[0]:.3f},{here[1]:.3f},{math.degrees(here[2]):.1f}")
        print(line)
        if a.csv:
            with open(a.csv, "a", encoding="utf-8") as fh:
                fh.write(line + "\n")
        return 0 if st == "SUCCEEDED" else 3
    finally:
        leg.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
