#!/usr/bin/env python3
"""진짜 Nav2 behavior_server에 bag(scan · tf)을 틀고, 실패가 이어지던 자리에서 후진 거리마다 받아 주는지 물어본다.

재생이라 로봇은 움직이지 않는다. 바로 714(뒤에 장애물)로 끝나면 refused, HOLD_S 동안 계속 돌면 accepted로 적고 취소한다.
사용: ROS_DOMAIN_ID=<빈 도메인> ask_backup.py <bag 폴더> <nav2_params.yaml> <결과 폴더> <시작 시각> <끝 시각>
"""
import csv
import os
import signal
import subprocess
import sys
import threading
import time
from collections import Counter

import rclpy
import rosbag2_py
import yaml
from builtin_interfaces.msg import Duration
from nav2_msgs.action import BackUp
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

ROBOT, SPEED, HOLD_S = "pode3", 0.08, 0.5
DISTANCES = (0.10, 0.08, 0.06, 0.04)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def wait(future, seconds):
    end = time.time() + seconds
    while not future.done() and time.time() < end:
        time.sleep(0.005)
    return future.result() if future.done() else None


def static_tf(folder):
    """bag 맨 앞에 한 번만 담긴 tf_static. 중간부터 틀면 빠지므로 따로 내보낸다."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=folder, storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ROBOT}/tf_static"]))
    return deserialize_message(r.read_next()[1], TFMessage)


def ask(client, d):
    goal = BackUp.Goal(speed=SPEED, time_allowance=Duration(sec=5))
    goal.target.x = -d
    h = wait(client.send_goal_async(goal), 2.0)
    if h is None or not h.accepted:
        return "no_answer"
    result = h.get_result_async()
    r = wait(result, HOLD_S)
    if r is None:
        h.cancel_goal_async()
        wait(result, 2.0)
        return "accepted"
    return f"refused{r.result.error_code}"


def main():
    folder, nav2, out, start, end = *sys.argv[1:4], float(sys.argv[4]), float(sys.argv[5])
    src = yaml.safe_load(open(nav2).read().replace("<robot_namespace>", f"/{ROBOT}"))
    params = {f"/{ROBOT}/controller_server": src["controller_server"],
              f"/{ROBOT}/behavior_server": src["behavior_server"],
              f"/{ROBOT}/local_costmap/local_costmap": src["local_costmap"]["local_costmap"]}
    # controller_server는 지역 코스트맵을 띄우려고만 켠다
    params[f"/{ROBOT}/controller_server"]["ros__parameters"].update(
        controller_plugins=["FollowPath"], goal_checker_plugins=["general_goal_checker"])
    for p in params.values():
        p["ros__parameters"].update(use_sim_time=True, initial_transform_timeout=120.0)
    path = f"{out}/params_backup.yaml"
    yaml.safe_dump(params, open(path, "w"))
    with open(f"{folder}/metadata.yaml") as f:
        t0 = yaml.safe_load(f)["rosbag2_bagfile_information"]["starting_time"][
            "nanoseconds_since_epoch"] / 1e9
    procs, logs = [], open(f"{out}/nodes_backup.log", "w")

    def run(*cmd):
        procs.append(subprocess.Popen(cmd, stdout=logs, stderr=subprocess.STDOUT,
                                      start_new_session=True))
    try:
        for pkg, name in (("nav2_controller", "controller_server"),
                          ("nav2_behaviors", "behavior_server")):
            run("ros2", "run", pkg, name, "--ros-args", "-r", f"__ns:=/{ROBOT}",
                "-r", "/tf:=tf", "-r", "/tf_static:=tf_static", "--params-file", path)
        run("ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args",
            "-r", f"__ns:=/{ROBOT}", "-r", "__node:=manager", "-p", "autostart:=false",
            "-p", "bond_timeout:=0.0", "-p", "use_sim_time:=true",
            "-p", "node_names:=[controller_server, behavior_server]")
        rclpy.init(args=["--ros-args", "-r", f"/tf:=/{ROBOT}/tf",
                         "-r", f"/tf_static:=/{ROBOT}/tf_static"])
        node = rclpy.create_node("asker", parameter_overrides=[Parameter("use_sim_time", value=True)])
        static_pub = node.create_publisher(TFMessage, f"/{ROBOT}/tf_static", LATCHED)
        static_pub.publish(static_tf(folder))
        buffer = Buffer()
        TransformListener(buffer, node)
        ex = MultiThreadedExecutor(4)
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        client = ActionClient(node, BackUp, f"/{ROBOT}/backup")
        manage = node.create_client(ManageLifecycleNodes, f"/{ROBOT}/manager/manage_nodes")
        manage.wait_for_service(30.0)
        run("ros2", "bag", "play", folder, "--clock", "100", "--start-offset",
            str(start - t0 - 30), "--topics", f"/{ROBOT}/tf", f"/{ROBOT}/scan")
        while not buffer.can_transform("odom", "base_footprint", Time()):
            time.sleep(0.1)
        ok = wait(manage.call_async(ManageLifecycleNodes.Request(command=0)), 25.0)
        if not (ok and ok.success):
            raise SystemExit("lifecycle startup failed, see nodes_backup.log")
        rows = []
        while (now := node.get_clock().now().nanoseconds * 1e-9) < end:
            if now < start:
                time.sleep(0.05)
                continue
            try:
                p = buffer.lookup_transform("map", "base_footprint", Time()).transform.translation
            except TransformException:
                continue
            rows.append({"t": f"{now:.2f}", "x": f"{p.x:.3f}", "y": f"{p.y:.3f}",
                         **{f"{d:.2f}": ask(client, d) for d in DISTANCES}})
        with open(f"{out}/backup_asks.csv", "w", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys())
            w.writeheader()
            w.writerows(rows)
        n = open(f"{out}/nodes_backup.log").read().count("dropping message")
        print("dropped scan logs", n, "(많으면 scan이 코스트맵에 안 들어간 것이라 결과를 쓰지 않는다)")
        print("asks", len(rows))
        for d in DISTANCES:
            print(f"{d:.2f} m", dict(Counter(r[f"{d:.2f}"] for r in rows)))
    finally:
        for s in (signal.SIGINT, signal.SIGKILL):
            for p in procs:
                if p.poll() is None:
                    os.killpg(p.pid, s)
            time.sleep(3)


main()
