#!/usr/bin/env python3
"""시험용 가짜 로봇: cmd_vel을 그대로 굴려 odom · scan · tf를 낸다. 끝날 때까지 한 줄에 하나씩 상태를 파일에 쓴다.

    fake_robot.py NS LOG [--box 거리] [--mute odom|scan|zeros --after 움직인 양] [--goal] [--intruder 움직인 양]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument("ns")
ap.add_argument("log")
ap.add_argument("--box", type=float, help="시작 자리에서 앞으로 이만큼(m)에 폭 20 cm 벽")
ap.add_argument("--mute")
ap.add_argument("--after", type=float, default=0.3)
ap.add_argument("--goal", action="store_true", help="달리는 중인 Nav2 goal이 있는 척")
ap.add_argument("--intruder", type=float, help="이만큼 움직인 뒤 다른 노드처럼 cmd_vel을 보낸다")
a = ap.parse_args()

rclpy.init()
n = rclpy.create_node("pinky_bringup", namespace=a.ns)
x = yaw = v = w = went = 0.0
odom, scan = n.create_publisher(Odometry, "odom", 10), n.create_publisher(LaserScan, "scan", 10)
tf, other = n.create_publisher(TFMessage, "tf", 10), n.create_publisher(Twist, "cmd_vel", 10)
kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
status = n.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status", kept)
status.publish(GoalStatusArray(status_list=[GoalStatus(status=2 if a.goal else 4)]))
log = open(a.log, "w", encoding="utf-8")


def on_cmd(m):
    global v, w
    v, w = m.linear.x, m.angular.z
    print(json.dumps(dict(t=time.time(), x=x, yaw=yaw, v=v, w=w)), file=log, flush=True)


n.create_subscription(Twist, "cmd_vel", on_cmd, 10)
last = time.monotonic()


def on_odom():
    global x, yaw, went, last
    now = time.monotonic()
    dt, last = now - last, now
    x, yaw, went = x + v * dt, yaw + w * dt, went + (abs(v) + abs(w)) * dt
    if a.intruder and went > a.intruder:
        other.publish(Twist(linear=Twist().linear, angular=Twist().angular.__class__(z=0.123)))
    if a.mute == "odom" and went > a.after:
        return
    m = Odometry()
    m.header.stamp = n.get_clock().now().to_msg()
    m.pose.pose.position.x = x
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    odom.publish(m)


def on_scan():
    if a.mute == "scan" and went > a.after:
        return
    m = LaserScan()
    k = 720
    m.angle_min, m.angle_increment, m.scan_time = -math.pi, 2 * math.pi / k, 0.1
    m.ranges = [1.5] * k
    if a.box:
        for i in range(k):
            b = m.angle_min + i * m.angle_increment + math.pi
            far = a.box - x + 0.017  # 라이다는 중심보다 17 mm 뒤
            if math.cos(b) > 0 and abs(far * math.tan(b)) < 0.10:
                m.ranges[i] = far / math.cos(b)
    if a.mute == "zeros" and went > a.after:  # 스캔은 오지만 값이 모두 0
        m.ranges = [0.0] * k
    scan.publish(m)
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = "map", "odom"
    tf.publish(TFMessage(transforms=[t]))


n.create_timer(1 / 30, on_odom)
n.create_timer(0.1, on_scan)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
sys.exit(0)
