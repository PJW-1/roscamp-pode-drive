#!/usr/bin/env python3
"""RL controller로 바꾸고 Nav2 goal을 한 번 보낸다. 로봇이 움직인다. Ctrl+C로 goal을 취소한다.
  python3 go.py pode2 --start 0.49 0.625 1.9199 --goal 1.645 0.55 0
끝 코드: 0 도착, 1 실패 · 거절, 130 Ctrl+C
"""
import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
NAMES = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
         GoalStatus.STATUS_CANCELED: "CANCELED"}
START_TOL_M, START_TOL_DEG = 0.05, 10.0  # AMCL이 이보다 벗어난 곳에 있다고 하면 보내지 않는다


def say(text):
    print(f"{time.strftime('%T')} {text}", flush=True)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def off(pose, want):
    turn = math.degrees(abs(math.remainder(pose[2] - want[2], 2 * math.pi)))
    return math.dist(pose[:2], want[:2]), turn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ns")
    ap.add_argument("--start", type=float, nargs=3, required=True)
    ap.add_argument("--goal", type=float, nargs=3, required=True)
    ap.add_argument("--controller", default="FollowPathRL")
    ap.add_argument("--timeout", type=float, default=90.0)
    ap.add_argument("--count", type=int, default=3, help="출발 전에 세는 초")
    a = ap.parse_args()
    # 신호는 직접 받는다: rclpy가 먼저 끝나면 취소를 보내지 못한다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("rl_video_go")
    amcl = []
    node.create_subscription(PoseWithCovarianceStamped, f"/{a.ns}/amcl_pose", amcl.append, LATCHED)
    select = node.create_publisher(String, f"/{a.ns}/controller_selector", LATCHED)
    nav = ActionClient(node, NavigateToPose, f"/{a.ns}/navigate_to_pose")

    def spin_until(done, limit):
        end = time.monotonic() + limit
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.05)
        return done()

    def pose():
        p = amcl[-1].pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    handle = None
    try:
        if not spin_until(lambda: amcl and nav.server_is_ready(), 20.0):
            say(f"보내지 않음: Nav2가 안 보이거나 AMCL 자세가 없다(자세 {len(amcl)}개)")
            return 1
        d, turn = off(pose(), a.start)
        say("AMCL 자세 (%.3f, %.3f, %.0f도), 출발점에서 %.1f cm · %.1f도"
            % (*pose()[:2], math.degrees(pose()[2]), d * 100, turn))
        if d > START_TOL_M or turn > START_TOL_DEG:
            say(f"보내지 않음: 출발점에서 {START_TOL_M * 100:.0f} cm · {START_TOL_DEG:.0f}도 넘게 벗어났다")
            return 1
        # 발행자를 끝까지 살려 둔다: 한 번만 보내고 끝내면 가끔 안 먹는다(docs/rl_quickstart.md)
        if not spin_until(lambda: select.get_subscription_count() > 0, 10.0):
            say("보내지 않음: controller를 고르는 노드가 안 보인다(RL이 아니라 RPP로 가게 된다)")
            return 1
        select.publish(String(data=a.controller))
        spin_until(lambda: False, 1.0)
        for n in range(a.count, 0, -1):
            say(f"출발 {n}")
            spin_until(lambda: False, 1.0)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = a.goal[:2]
        goal.pose.pose.orientation.z = math.sin(a.goal[2] / 2)
        goal.pose.pose.orientation.w = math.cos(a.goal[2] / 2)
        t0 = time.monotonic()
        sent = nav.send_goal_async(goal)
        spin_until(sent.done, 10.0)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            say("goal을 받지 않았다" if handle else "goal 응답이 10 s 안에 없다: 바로 run.sh stop을 친다")
            handle = None
            return 1
        say("출발(goal 받음). 멈추려면 Ctrl+C")
        result = handle.get_result_async()
        if not spin_until(result.done, a.timeout):
            say(f"{a.timeout:.0f} s가 지나 취소한다")
            spin_until(handle.cancel_goal_async().done, 5.0)
            spin_until(result.done, 5.0)
        status = NAMES.get(result.result().status, "?") if result.done() else "NO_RESULT"
        took = time.monotonic() - t0
        spin_until(lambda: False, 1.0)
        d, turn = off(pose(), a.goal)
        say("%s %.1f s, AMCL로 목표에서 %.1f cm · %.1f도" % (status, took, d * 100, turn))
        return 0 if status == "SUCCEEDED" else 1
    except KeyboardInterrupt:
        say("Ctrl+C: goal 취소")
        if handle is not None:
            cancel = handle.cancel_goal_async()
            spin_until(cancel.done, 3.0)
            say("취소를 받음" if cancel.done() else "취소 응답이 없다")
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
