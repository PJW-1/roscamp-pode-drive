#!/usr/bin/env python3
"""RL controller로 바꾸고 Nav2 goal을 한 번 보낸다. 로봇이 움직인다. Ctrl+C로 goal을 취소한다.
  python3 go.py pode2 --start 0.49 0.625 1.9199 --goal 1.645 0.55 0
끝 코드: 0 도착, 1 실패 · 거절(goal이 남지 않음), 3 goal이 남았을 수 있음(run.sh가 바로 내린다), 130 Ctrl+C
"""
import argparse
import math
import signal
import sys
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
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
    try:
        print(f"{time.strftime('%T')} {text}", flush=True)
    except OSError:  # 받는 쪽이 먼저 끝나도 취소는 보내야 한다
        pass


asked = []  # 받은 신호. rclpy 안에서 바로 예외를 내면 다른 오류로 바뀌므로 표시만 하고 spin_until이 본다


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
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):  # 터미널을 닫아도 취소한다
        signal.signal(s, lambda *_: asked.append(1))
    node = rclpy.create_node("rl_video_go")
    amcl = []
    node.create_subscription(PoseWithCovarianceStamped, f"/{a.ns}/amcl_pose", amcl.append, LATCHED)
    select = node.create_publisher(String, f"/{a.ns}/controller_selector", LATCHED)
    nav = ActionClient(node, NavigateToPose, f"/{a.ns}/navigate_to_pose")
    stop = node.create_client(CancelGoal, f"/{a.ns}/navigate_to_pose/_action/cancel_goal")

    canceling = []

    def spin_until(done, limit):
        end = time.monotonic() + limit
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if asked and not canceling:
                raise KeyboardInterrupt
        return done()

    def pose():
        p = amcl[-1].pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def cancel_all():
        """goal 번호 없이 모두 취소한다. 응답을 받기 전의 goal도 멈춘다"""
        canceling.append(1)
        for _ in range(4):
            ask = stop.call_async(CancelGoal.Request())
            spin_until(ask.done, 1.0)
            if ask.done() and ask.result().goals_canceling:
                return True
            spin_until(lambda: False, 0.3)
        return False

    sent = None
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
            if handle:
                say("goal을 받지 않았다")
                return 1
            say("goal 응답이 10 s 안에 없다. " + ("취소를 받음" if cancel_all() else "취소 응답도 없다"))
            return 3
        say("출발(goal 받음). 멈추려면 Ctrl+C")
        result = handle.get_result_async()
        seen = [time.monotonic()]

        def over():
            """결과가 왔거나, 다른 터미널의 stop으로 Nav2가 2 s 넘게 안 보인다"""
            if nav.server_is_ready():
                seen[0] = time.monotonic()
            return result.done() or time.monotonic() - seen[0] > 2.0

        if spin_until(over, a.timeout) and not result.done():
            say("Nav2가 내려갔다")
            return 3
        if not result.done():
            say(f"{a.timeout:.0f} s가 지나 취소한다")
            cancel_all()
            spin_until(result.done, 5.0)
        status = NAMES.get(result.result().status, "?") if result.done() else "NO_RESULT"
        took = time.monotonic() - t0
        spin_until(lambda: False, 1.0)
        d, turn = off(pose(), a.goal)
        say("%s %.1f s, AMCL로 목표에서 %.1f cm · %.1f도" % (status, took, d * 100, turn))
        return 3 if status == "NO_RESULT" else 0 if status == "SUCCEEDED" else 1
    except KeyboardInterrupt:
        if sent is None:
            say("Ctrl+C: goal을 보내기 전이다")
        else:
            say("Ctrl+C: " + ("취소를 받음" if cancel_all() else "취소 응답이 없다"))
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        code = main()
    except Exception:
        traceback.print_exc()
        code = 3
    sys.exit(code)
