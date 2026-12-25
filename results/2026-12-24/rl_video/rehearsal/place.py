"""Gazebo에 상자 둘을 놓거나(boxes) 로봇을 출발점에 놓고 AMCL을 맞춘다(back). 자리는 gz/scene.yaml
상자 2를 옮긴 자리에 두려면 STUB_SHIFT="0.05 0"(동쪽 · 북쪽 m)로 boxes를, 제자리로 옮기려면 fix를 부른다"""
import math
import os
import sys
import time

sys.path[:0] = ["/opt/ros/jazzy/opt/gz_transport_vendor/lib/python", "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python", os.environ["REPO"] + "/tools/nav_bench"]
import movers as mv  # noqa: E402
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node  # noqa: E402

node, cfg = Node(), mv.load(os.environ["RH"] + "/../gz/scene.yaml")
start = cfg["start"]
half = math.radians(start["yaw_deg"]) / 2


def put(name, x, y, z, a=0.0):
    r = Pose_V()
    p = r.pose.add()
    p.name = name
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.z, p.orientation.w = math.sin(a), math.cos(a)
    print("put", name, node.request("/world/arena/set_pose_vector", r, Pose_V, Boolean, 2000)[0], flush=True)


if sys.argv[1] == "boxes":
    east, north = map(float, os.environ.get("STUB_SHIFT", "0 0").split())
    for k in cfg["scenarios"]["video"]:
        m, r = cfg["movers"][k], EntityFactory()
        r.sdf = mv.sdf(m)
        x, y = m.path[0]
        r.pose.position.x, r.pose.position.y = (x + east, y + north) if k == "box_2" else (x, y)
        print(k, node.request("/world/arena/create", r, EntityFactory, Boolean, 5000)[0], flush=True)
elif sys.argv[1] == "fix":
    put("bench_box_2", *cfg["movers"]["box_2"].path[0], 0.0)
else:
    put("pode1", start["x"], start["y"], 0.01, half)
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    rclpy.init()
    q = rclpy.create_node("e2e")
    pub = q.create_publisher(PoseWithCovarianceStamped, "/pode1/initialpose", 1)
    time.sleep(1)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = "map"
    m.pose.pose.position.x, m.pose.pose.position.y = start["x"], start["y"]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(half), math.cos(half)
    m.pose.covariance[0] = m.pose.covariance[7] = 0.0025
    m.pose.covariance[35] = 0.01
    for _ in range(3):
        pub.publish(m)
        time.sleep(1)
