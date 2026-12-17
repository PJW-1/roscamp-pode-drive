#!/usr/bin/env python3
"""서 있는 로봇 앞 주머니 장면에서 라티스가 길을 내는지 계획만 본다(기준 ../../README.md).

장면(map 틀, 12-15 실물 · zigzag.yaml 바탕): 서 있는 로봇 자리는 그대로 두고, 카트를 서쪽으로 · 캔을 동쪽으로 옮겨
장애물 사이(주머니)를 맞춘다. 지나갈 틈은 카트 남쪽과 로봇 북쪽이다. 장애물은 1 cm 지도 사본에 칠한다.
계획기가 보는 몸은 시연 설정의 전역 costmap 몸(정사각형 + 1 cm) 그대로이고, 판정은 실제 14점 몸으로 한다.
사용: ROS_DOMAIN_ID=<빈 도메인> pocket.py <결과 폴더> [forward]    # 칸 넷 × 계획기 둘. forward: 라티스의 후진을 막는다(12-13 L1)
"""
import csv
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

from body import Grid, body_gaps, footprint, polygon_gap

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
MAPS = REPO / "tools/real_pode/maps"
PARAMS = REPO / "pode/pode_nav_config/params"
sys.path.insert(0, str(REPO / "pode/pode_nav_config/launch"))
NS = "pocket"
CELLS = [(g, p) for p in (0.25, 0.30) for g in (0.18, 0.20)]  # (틈, 주머니) m
AISLE = (0.404, 0.754)  # 중앙 통로 남 · 북 진열대 면 y
PODE = (1.09, 1.21, 0.112)  # 서 있는 로봇 서 · 동쪽 면 x, 폭
GOAL = (1.645, 0.55, 0.0)  # M_E
# 시작: O_IN, 12-15 실물에서 막혀 선 두 자리, 전역 직선 길 위에서 로봇 2 cm 앞
STARTS = {"o_in": (0.49, 0.625, 110.0), "real1": (0.959, 0.558, 15.0), "real3": (0.985, 0.607, -26.0),
          "nose": (1.03, 0.572, 0.0)}

FORWARD = sys.argv[2:] == ["forward"]


def obstacles(gap, pocket):
    """막힌 사각형 (x0, x1, y0, y1)과 원 (x, y, r)."""
    west, east, width = PODE
    top = AISLE[1] - gap
    cart = (west - pocket - 0.14, west - pocket, AISLE[0] + gap, AISLE[1] - 0.02)
    return [cart, (west, east, top - width, top)], [(east + pocket + 0.033, 0.701, 0.033)]


def paint(src, gap, pocket, out):
    from PIL import Image
    meta = yaml.safe_load(src.read_text())
    img = np.flipud(np.array(Image.open(src.parent / meta["image"]).convert("L"))).copy()
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    h, w = img.shape
    x0, y0 = ox + np.arange(w) * res, oy + np.arange(h) * res  # 칸의 서 · 남쪽 변
    X, Y = np.meshgrid(x0, y0)
    boxes, discs = obstacles(gap, pocket)
    e = 1e-6  # 칸과 조금이라도 겹치면 막힘
    for a, b, c, d in boxes:
        img[(X + res > a + e) & (X < b - e) & (Y + res > c + e) & (Y < d - e)] = 0
    for x, y, r in discs:
        dx = np.maximum(np.maximum(X - x, x - X - res), 0)
        dy = np.maximum(np.maximum(Y - y, y - Y - res), 0)
        img[np.hypot(dx, dy) < r] = 0
    Image.fromarray(np.flipud(img)).save(out.with_suffix(".pgm"))
    out.with_suffix(".yaml").write_text(yaml.safe_dump({**meta, "image": out.with_suffix(".pgm").name}))
    return out.with_suffix(".yaml")


def params(map_yaml, planner):
    from pode_nav_params import LATTICE_ID, merge, with_lattice_on_block
    data = yaml.safe_load((PARAMS / "nav2_params.yaml").read_text())
    merge(data, yaml.safe_load((PARAMS / "keepout.yaml").read_text()))
    with_lattice_on_block(data, PARAMS)
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]  # 장애물은 지도에 칠했다
    data["planner_server"]["ros__parameters"][LATTICE_ID]["allow_reverse_expansion"] = not FORWARD
    data["map_server"].setdefault("ros__parameters", {})["yaml_filename"] = str(map_yaml)
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(MAPS / "arena_v7_keepout.yaml")
    nodes = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server", "global_costmap")
    text = yaml.safe_dump({NS: {k: data[k] for k in nodes}}, sort_keys=False)
    return text.replace("<robot_namespace>", "/" + NS)


def passed(path, gap):
    """서 있는 로봇 옆을 북쪽 틈으로 지나갔나(로봇 서 · 동쪽 면 사이의 길 점이 모두 틈 안)."""
    side = [y for x, y, _ in path if PODE[0] <= x <= PODE[1]]
    return bool(side) and all(AISLE[1] - gap < y < AISLE[1] for y in side)


def cell(gap, pocket, planner, out, rows):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    name = f"g{gap * 100:.0f}_p{pocket * 100:.0f}"
    map_yaml = paint(MAPS / "arena_v7_a1.yaml", gap, pocket, out / name)
    y = out / f"{name}_{planner}.params.yaml"
    y.write_text(params(map_yaml, planner))
    log = open(out / f"{name}_{planner}.log", "w")
    ns = ["--ros-args", "-r", f"__ns:=/{NS}", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"]
    procs = []

    def up(exe, *args):
        procs.append(subprocess.Popen([f"/opt/ros/jazzy/lib/{exe}", *args], stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True))
    up("tf2_ros/static_transform_publisher", "--x", "0.49", "--y", "0.625", "--frame-id", "map",
       "--child-frame-id", "base_footprint", *ns)
    names = []
    for exe in ("nav2_map_server/map_server:map_server", "nav2_map_server/map_server:keepout_mask_server",
                "nav2_map_server/costmap_filter_info_server:costmap_filter_info_server", "nav2_planner/planner_server:planner_server"):
        exe, node_name = exe.split(":")
        names.append(node_name)
        up(exe, *ns, "-r", f"__node:={node_name}", "--params-file", str(y))
    up("nav2_lifecycle_manager/lifecycle_manager", *ns, "-p", "autostart:=true", "-p", f"node_names:=[{','.join(names)}]")
    node = rclpy.create_node("asker", namespace="/" + NS)
    spin = threading.Event()

    def wait(future, limit):
        end = time.monotonic() + limit
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return future.result() if future.done() else None

    def at(x, y, deg):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(math.radians(deg) / 2), math.cos(math.radians(deg) / 2)
        return p
    try:
        client = ActionClient(node, ComputePathToPose, f"/{NS}/compute_path_to_pose")
        assert client.wait_for_server(60.0), "no planner"
        up_by = time.monotonic() + 60
        while "Managed nodes are active" not in open(log.name).read():
            if time.monotonic() > up_by:
                raise SystemExit(f"{name}: Nav2 not active, see {log.name}")
            time.sleep(0.5)
        time.sleep(3.0)
        grid = Grid(map_yaml)
        body = footprint(yaml.safe_load((PARAMS / "nav2_params.yaml").read_text())
                         ["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
        for start, pose in STARTS.items():
            g = ComputePathToPose.Goal(goal=at(*GOAL), start=at(*pose), planner_id=planner, use_start=True)
            handle = wait(client.send_goal_async(g), 5.0)
            res = wait(handle.get_result_async(), 10.0).result
            path = [(p.pose.position.x, p.pose.position.y,
                     2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)) for p in res.path.poses]
            row = dict(gap_cm=round(gap * 100), pocket_cm=round(pocket * 100), planner=planner, start=start,
                       start_gap_cm=round(polygon_gap(grid, body, pose[0], pose[1], math.radians(pose[2])) * 100, 1),
                       error=res.error_code, through=passed(path, gap), body_gap_cm="", length_m="",
                       ms=round(res.planning_time.sec * 1e3 + res.planning_time.nanosec * 1e-6))
            if path:
                if planner == "GridBased":  # 중간 방향을 주지 않는다: 길 방향으로 놓는다
                    gap_m = body_gaps(grid, body, path, math.radians(pose[2]), 0.0)[0]
                else:
                    gap_m = min(polygon_gap(grid, body, *p) for p in path)
                row |= dict(body_gap_cm=round(gap_m * 100, 1),
                            length_m=round(sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:])), 2))
                np.save(out / f"{name}_{planner}_{start}.npy", np.array(path))
            row["ok"] = bool(row["through"] and path and gap_m > 0.0)
            rows.append(row)
            print(row, flush=True)
    finally:
        spin.set()
        node.destroy_node()
        for p in reversed(procs):
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(2)
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def main():
    import rclpy
    out = Path(sys.argv[1])
    out.mkdir(parents=True)
    rclpy.init()
    rows = []
    for gap, pocket in CELLS:
        for planner in ("GridBased", "LatticeOnBlock"):
            cell(gap, pocket, planner, out, rows)
    with open(out / "pocket.csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
