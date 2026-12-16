#!/usr/bin/env python3
"""진짜 Nav2 planner_server에 bag(scan · tf)을 틀고 로그의 실패 · 성공 시각마다 같은 목표로 길을 물어본다.

변형마다 planner_server를 하나씩 띄운다: base(실물 설정 그대로), nokeep(금지 구역 없음),
noself(0.10 m 안 점 = 로봇 몸 반사를 안 찍음), noscan(scan을 안 씀), back(실물 설정, 물러난 자리에서. 기본 0.10 m).
207(코스트맵 갱신 기다리다 시간 초과)은 길 없음이 아니라 다시 묻는다.
사용: ROS_DOMAIN_ID=<빈 도메인> replay_planner.py <bag 폴더> <launch 로그> <nav2_params.yaml> <지도 yaml>
      <keepout yaml> <결과 폴더> [배속=1] [물러나는 거리=0.10]
"""
import copy
import csv
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import rclpy
import rosbag2_py
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

ROBOT = "pode3"
VARIANTS = ("base", "nokeep", "noself", "noscan", "back")
ASK_S = 0.8  # 다음 사건(약 1 s 뒤) 전에 끝낸다
BACK_M = float(sys.argv[8]) if len(sys.argv) > 8 else 0.10
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
FAIL = re.compile(r"\[(\d+\.\d+)\] \[\w+\.planner_server\]: GridBased plugin failed to plan from "
                  r"\(([-\d.]+), ([-\d.]+)\) to \(([-\d.]+), ([-\d.]+)\)")


def params_for(variant, nav2, keepout):
    src = yaml.safe_load(open(nav2).read().replace("<robot_namespace>", f"/{ROBOT}"))
    planner = copy.deepcopy(src["planner_server"])
    cm = copy.deepcopy(src["global_costmap"]["global_costmap"])
    p = cm["ros__parameters"]
    p["use_sim_time"] = planner["ros__parameters"]["use_sim_time"] = True
    p["static_layer"]["map_topic"] = "/replay/map"
    p["initial_transform_timeout"] = 120.0
    if variant == "noself":
        p["obstacle_layer"]["scan"]["obstacle_min_range"] = 0.10
    if variant == "noscan":
        p["plugins"] = [n for n in p["plugins"] if n != "obstacle_layer"]
    if variant != "nokeep":
        extra = yaml.safe_load(open(KEEP_PARAMS).read())["global_costmap"]["global_costmap"]
        p.update(copy.deepcopy(extra["ros__parameters"]))
        p["keepout_filter"]["filter_info_topic"] = "/replay/filter_info"
    ns = f"/replay/{variant}"
    return {f"{ns}/planner_server": planner, f"{ns}/global_costmap/global_costmap": cm}


KEEP_PARAMS = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "../../../../pode/pode_nav_config/params/keepout.yaml")


class Asker(rclpy.node.Node):
    def __init__(self):
        super().__init__("asker", namespace="/replay",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.grid, self.ask, self.clear = {}, {}, {}
        for v in VARIANTS:
            self.ask[v] = ActionClient(self, ComputePathToPose, f"/replay/{v}/compute_path_to_pose")
            self.clear[v] = self.create_client(
                ClearEntireCostmap, f"/replay/{v}/global_costmap/clear_entirely_global_costmap")
            self.create_subscription(OccupancyGrid, f"/replay/{v}/global_costmap/costmap",
                                     lambda m, v=v: self.grid.__setitem__(v, m), LATCHED)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def cost(self, v, x, y):
        m = self.grid.get(v)
        if m is None:
            return None
        i = math.floor((x - m.info.origin.position.x) / m.info.resolution)
        j = math.floor((y - m.info.origin.position.y) / m.info.resolution)
        if not (0 <= i < m.info.width and 0 <= j < m.info.height):
            return None
        return m.data[j * m.info.width + i]

    def plan(self, v, goal, start=None):
        g = ComputePathToPose.Goal(goal=self._at(goal), planner_id="GridBased",
                                   use_start=start is not None)
        if start is not None:
            g.start = self._at(start)
        handle = wait(self.ask[v].send_goal_async(g))
        if handle is None or not handle.accepted:
            return "no_answer"
        res = wait(handle.get_result_async())
        if res is None:
            return "no_answer"
        n = len(res.result.path.poses)
        return "ok" if res.status == 4 and n else f"fail{res.result.error_code}"

    @staticmethod
    def _at(xy):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = float(xy[0]), float(xy[1])
        p.pose.orientation.w = 1.0
        return p


def wait(future, limit=5.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return future.result() if done.wait(limit) else None


def picture(m, pose):
    """비용 100(막힘) #, 99(몸 안쪽 반지름) +, 로봇 R. 로봇 둘레 0.5 m만."""
    r, w = m.info.resolution, m.info.width
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    ri, rj = math.floor((pose[0] - ox) / r), math.floor((pose[1] - oy) / r)
    out = []
    for j in range(min(m.info.height - 1, rj + 10), max(-1, rj - 11), -1):
        row = ""
        for i in range(max(0, ri - 12), min(w, ri + 8)):
            c = m.data[j * w + i]
            row += "R" if (i, j) == (ri, rj) else "#" if c == 100 else "+" if c == 99 else "."
        out.append(f"{oy + (j + .5) * r:5.2f} {row}")
    return "\n".join(out)


def static_tf(folder):
    """bag 맨 앞에 한 번만 담긴 tf_static. 중간부터 틀면 빠지므로 따로 내보낸다."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=folder, storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ROBOT}/tf_static"]))
    return deserialize_message(r.read_next()[1], TFMessage)


def main():
    folder, log, nav2, map_yaml, keep_yaml, out = sys.argv[1:7]
    rate = float(sys.argv[7]) if len(sys.argv) > 7 else 1.0
    text = open(log, errors="replace").read()
    events = [(float(t), "fail", (float(c), float(d))) for t, _, _, c, d in FAIL.findall(text)]
    events += [(t, "plan", g) for t, g in plans_in(folder)]
    events.sort()
    procs, logs = [], open(f"{out}/nodes.log", "w")

    def run(*cmd):
        procs.append(subprocess.Popen(cmd, stdout=logs, stderr=subprocess.STDOUT,
                                      start_new_session=True))
    sim = ["-p", "use_sim_time:=true"]
    try:
        run("ros2", "run", "nav2_map_server", "map_server", "--ros-args", "-r", "__ns:=/replay",
            "-r", "__node:=map_server", "-p", f"yaml_filename:={map_yaml}", *sim)
        run("ros2", "run", "nav2_map_server", "map_server", "--ros-args", "-r", "__ns:=/replay",
            "-r", "__node:=mask_server", "-p", f"yaml_filename:={keep_yaml}",
            "-p", "topic_name:=/replay/mask", *sim)
        run("ros2", "run", "nav2_map_server", "costmap_filter_info_server", "--ros-args",
            "-r", "__ns:=/replay", "-r", "__node:=info_server", "-p", "type:=0",
            "-p", "filter_info_topic:=/replay/filter_info", "-p", "mask_topic:=/replay/mask",
            "-p", "base:=0.0", "-p", "multiplier:=1.0", *sim)
        for v in VARIANTS:
            path = f"{out}/params_{v}.yaml"
            yaml.safe_dump(params_for(v, nav2, keep_yaml), open(path, "w"))
            run("ros2", "run", "nav2_planner", "planner_server", "--ros-args",
                "-r", f"__ns:=/replay/{v}", "-r", f"/tf:=/{ROBOT}/tf",
                "-r", f"/tf_static:=/{ROBOT}/tf_static", "-r", f"tf:=/{ROBOT}/tf",
                "-r", f"tf_static:=/{ROBOT}/tf_static", "--params-file", path)
        names = ["map_server", "mask_server", "info_server"] + [f"{v}/planner_server"
                                                                for v in VARIANTS]
        run("ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args",
            "-r", "__ns:=/replay", "-r", "__node:=manager", "-p", "autostart:=false",
            "-p", "bond_timeout:=0.0", "-p", f"node_names:={names}", *sim)
        rclpy.init(args=["--ros-args", "-r", f"/tf:=/{ROBOT}/tf", "-r",
                         f"/tf_static:=/{ROBOT}/tf_static"])
        node, ex = Asker(), MultiThreadedExecutor(8)
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        static_pub = node.create_publisher(TFMessage, f"/{ROBOT}/tf_static", LATCHED)
        static_pub.publish(static_tf(folder))
        t0 = bag_start(folder)
        run("ros2", "bag", "play", folder, "--clock", "100", "--rate", str(rate),
            "--start-offset", str(max(0.0, events[0][0] - t0 - 60)),
            "--topics", f"/{ROBOT}/tf", f"/{ROBOT}/scan")
        manage = node.create_client(ManageLifecycleNodes, "/replay/manager/manage_nodes")
        manage.wait_for_service(30.0)
        while node.pose() is None:  # tf보다 먼저 켜면 코스트맵이 활성화되지 않는다
            time.sleep(0.1)
        ok = wait(manage.call_async(ManageLifecycleNodes.Request(command=0)), 60.0)
        if not (ok and ok.success):
            raise SystemExit("lifecycle startup failed, see nodes.log")
        rows = ask_all(node, events, out)
        with open(f"{out}/replay_events.csv", "w", newline="") as f:
            w = csv.DictWriter(f, rows[0].keys())
            w.writeheader()
            w.writerows(rows)
        n = open(f"{out}/nodes.log").read().count("dropping message")
        print("dropped scan logs", n, "(많으면 scan이 코스트맵에 안 들어간 것이라 결과를 쓰지 않는다)")
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(3)
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)


def ask_all(node, events, out):
    rows, pics = [], open(f"{out}/pictures.txt", "w")
    for t, kind, goal in events:
        while node.now_s() < t:
            time.sleep(0.005)
        pose = node.pose()
        row = dict(kind=kind, t=f"{t:.2f}", late_s=f"{node.now_s() - t:.2f}")
        if pose is None:
            print(f"{t:.2f}: no tf pose, skipped", flush=True)
            continue
        back = (pose[0] - BACK_M * math.cos(pose[2]), pose[1] - BACK_M * math.sin(pose[2]))
        row |= dict(x=f"{pose[0]:.3f}", y=f"{pose[1]:.3f}",
                    yaw_deg=round(math.degrees(pose[2])), goal=f"{goal[0]:.2f} {goal[1]:.2f}")
        for v in VARIANTS:
            row[f"cell_{v}"] = node.cost(v, *pose[:2])
        row["cell_back"] = node.cost("base", *back)
        grid = node.grid["base"]

        def ask(v):
            end = time.monotonic() + ASK_S
            while True:
                row[f"plan_{v}"] = node.plan(v, goal, back if v == "back" else None)
                if row[f"plan_{v}"] != "fail207" or time.monotonic() > end:
                    return
        jobs = [threading.Thread(target=ask, args=(v,)) for v in VARIANTS]
        for j in jobs:
            j.start()
        for j in jobs:
            j.join()
        if kind == "fail":
            pics.write(f"{t:.2f} goal {goal} pose {pose}\n{picture(grid, pose)}\n\n")
            for v in VARIANTS:  # 실물 트리처럼 실패 뒤 전역 코스트맵을 비운다
                node.clear[v].call_async(ClearEntireCostmap.Request())
        rows.append(row)
        print(row, flush=True)
    return rows


def reader_of(folder):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=folder, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    return r


def bag_start(folder):
    return reader_of(folder).get_metadata().starting_time.nanoseconds * 1e-9


def plans_in(folder):
    r = reader_of(folder)
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ROBOT}/plan"]))
    out = []
    while r.has_next():
        _, data, at = r.read_next()
        p = deserialize_message(data, Path).poses[-1].pose.position
        out.append((at * 1e-9, (p.x, p.y)))
    return out


if __name__ == "__main__":
    main()
