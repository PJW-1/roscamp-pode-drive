#!/usr/bin/env python3
"""서 있는 로봇의 토픽을 PC에서 듣고 적는다(아무것도 보내지 않는다).  stand_check.py NAMESPACE 초"""
import sys
import time
from collections import Counter

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from fleet_interfaces.msg import AvoidanceCandidate, AvoidanceState, RobotState

ns, seconds = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = Node("stand_check")
count, last, moving = Counter(), {}, Counter()


def take(name):
    def on(msg):
        count[name] += 1
        last[name] = msg
        if isinstance(msg, Twist) and (msg.linear.x or msg.angular.z):
            moving[name] += 1
        if name == "odom" and (abs(msg.twist.twist.linear.x) > 0.005 or abs(msg.twist.twist.angular.z) > 0.02):
            moving[name] += 1
        if name == "tf" and not msg.transforms:
            moving["tf_empty"] += 1
    return on


for name, kind in (("scan", LaserScan), ("scan_filtered", LaserScan), ("odom", Odometry), ("cmd_vel", Twist),
                   ("cmd_vel_nav", Twist), ("cmd_vel_avoid", Twist), ("tf", TFMessage),
                   ("amcl_pose", PoseWithCovarianceStamped), ("state", RobotState),
                   ("avoidance/state", AvoidanceState), ("avoidance/candidate", AvoidanceCandidate)):
    node.create_subscription(kind, f"/{ns}/{name}", take(name), qos_profile_sensor_data)
end = time.monotonic() + 6
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.2)
count.clear(); moving.clear()
t0 = time.monotonic()
while time.monotonic() - t0 < seconds:
    rclpy.spin_once(node, timeout_sec=0.2)
dt = time.monotonic() - t0
print("Hz:", ", ".join(f"{k} {v / dt:.1f}" for k, v in sorted(count.items())))
print("moving messages (should be empty):", {k: v for k, v in moving.items() if k != "tf_empty"}, "| empty tf:", moving["tf_empty"])
print("cmd_vel publishers:", sorted(i.node_name for i in node.get_publishers_info_by_topic(f"/{ns}/cmd_vel")))
if "state" in last:
    s = last["state"]
    print("state:", {f: getattr(s, f) for f in ("state", "detail", "mode", "reason") if hasattr(s, f)})
if "avoidance/state" in last:
    print("avoidance:", last["avoidance/state"].state, last["avoidance/state"].reason)
print("nodes:", " ".join(sorted(n for n, space in node.get_node_names_and_namespaces() if space.startswith(f"/{ns}"))))
node.destroy_node()
rclpy.shutdown()
