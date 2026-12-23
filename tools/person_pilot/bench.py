#!/usr/bin/env python3
"""네 방식을 같은 사람 앞에서 비교하는 판 (Gazebo). tools/nav_bench/run_bench.sh가 BENCH_NODE로 부른다. 돌리는 법은 README.md.

판마다: 로봇을 출발점으로 옮기고, 길을 정하고, 방식(gate.py의 ARMS)을 고르고, 사람을 걷게 한다. 도착 · 사람과 닿음 · 벽과 닿음 ·
시간 초과 가운데 먼저 오는 것에서 끝난다. 닿음은 참 위치로 잰다. 기록은 OUT/<장면>_<방식>_<판>.json이다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / "tools" / "nav_bench")]
import bench_node as bn  # noqa: E402
import gate  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import scene as sc  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose  # noqa: E402
from nav_msgs.msg import Path as NavPath  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402


def load(path):
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    cfg["movers"] = {"person": mv.Mover("person", "cylinder", (sc.R, sc.H), (sc.PARK,), 0.0)}
    cfg["scenarios"] = {name: ["person"] for name in cfg["scenes"]}
    cfg["controllers"] = list(cfg["arms"])
    return cfg


class PersonBench(bn.Bench):
    def __init__(self, cfg, scenario, out):
        super().__init__(cfg, scenario, out)
        self.spec, ns = cfg["scenes"][scenario], cfg["robot"]
        self.body, self.statics = mt.footprint(), mt.arena_rects()
        self.person = self.progress = self.hit = None
        self.arm_pub = self.create_publisher(String, f"/{ns}/person_pilot/arm", bn.QoSProfile(
            depth=1, reliability=bn.ReliabilityPolicy.RELIABLE, durability=bn.DurabilityPolicy.TRANSIENT_LOCAL))
        self.path_pub = self.create_publisher(NavPath, f"/{ns}/person_pilot/path", bn.QoSProfile(
            depth=1, reliability=bn.ReliabilityPolicy.RELIABLE, durability=bn.DurabilityPolicy.TRANSIENT_LOCAL))
        self.mark_pub = self.create_publisher(MarkerArray, "/sim/person_markers", bn.QoSProfile(
            depth=1, reliability=bn.ReliabilityPolicy.RELIABLE, durability=bn.DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, f"/{ns}/person_pilot/log", self._on_log, 50)
        self.plan = ActionClient(self, ComputePathToPose, f"/{ns}/compute_path_to_pose")
        self.follow = ActionClient(self, FollowPath, f"/{ns}/follow_path")
        self.logged = 0.0

    # ---- 사람 ----
    def _tick(self):
        t = self.now()
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        x, y, vx, vy = (*sc.PARK, 0.0, 0.0)
        if self.person is not None and self.robot is not None:
            self.person.step(dt, self.robot, self.progress.step(self.robot))
            x, y, vx, vy = self.person.pose()
        self.poses["person"] = (x, y, 0.0)
        self.push_poses()
        self._mark(x, y)
        if self.rec is not None and self.robot is not None:
            self.rec["person"].append([t, x, y, vx, vy])
            shape = mv.to_world(self.body, *self.robot, self.robot_yaw)
            body = mv.poly_dist(shape, mv.mover_shape(self.active[0], (x, y, 0.0)))
            wall = min(mv.poly_dist(shape, r) for r in self.statics)
            self.rec["gap"].append([t, round(body, 4), round(wall, 4)])
            if self.hit is None and body <= self.cfg["collision_m"]:
                self.hit = "person"
            elif self.hit is None and wall <= self.cfg["collision_m"]:
                self.hit = "wall"

    def _mark(self, x, y):
        m = Marker()
        m.header.frame_id, m.ns, m.id, m.type = "map", "person", 0, Marker.CYLINDER
        m.action = Marker.ADD if x < 4.0 else Marker.DELETE
        m.pose.position.x, m.pose.position.y, m.pose.position.z, m.pose.orientation.w = x, y, sc.H / 2, 1.0
        m.scale.x = m.scale.y = 2 * sc.R
        m.scale.z, m.color.r, m.color.a = sc.H, 1.0, 1.0
        self.mark_pub.publish(MarkerArray(markers=[m]))

    def _on_log(self, m):
        self.logged = self.now()
        if self.rec is not None:
            self.rec["log"].append(json.loads(m.data))

    @staticmethod
    def new_rec():
        return {"truth": [], "cmd": [], "scan_min": [], "movers": [], "plans": [], "person": [], "gap": [], "log": []}

    # ---- 길 ----
    def pose_msg(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = bn.quat(yaw)
        return p

    def path_msg(self, pts):
        m = NavPath()
        m.header.frame_id = "map"
        for k, (x, y) in enumerate(pts):
            a, b = (pts[k], pts[k + 1]) if k + 1 < len(pts) else (pts[k - 1], pts[k])
            m.poses.append(self.pose_msg(x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
        return m

    def ask(self, client, goal, timeout_s=20.0):
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("no action server")
        future = client.send_goal_async(goal)
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.result().accepted:
            return None
        return future.result()

    def route(self, repeat):
        """이 판의 길: 청소는 줄 그대로, 운반은 사람이 없을 때 Nav2 planner가 낸 길."""
        if "lanes" in self.spec:
            a, b = self.spec["lanes"][repeat % len(self.spec["lanes"])]
            n = max(2, round(math.dist(a, b) / 0.025) + 1)
            return [(a[0] + (b[0] - a[0]) * k / (n - 1), a[1] + (b[1] - a[1]) * k / (n - 1)) for k in range(n)]
        g = self.cfg["goal"]
        goal = ComputePathToPose.Goal()
        goal.goal, goal.use_start = self.pose_msg(g["x"], g["y"], math.radians(g["yaw_deg"])), False
        for _ in range(5):
            handle = self.ask(self.plan, goal)
            if handle is not None:
                res = handle.get_result_async()
                while rclpy.ok() and not res.done():
                    rclpy.spin_once(self, timeout_sec=0.05)
                pts = [(p.pose.position.x, p.pose.position.y) for p in res.result().result.path.poses]
                if len(pts) >= 2:
                    return pts
            self.wait(1.0)
        raise RuntimeError("the planner gave no path")

    # ---- 판 ----
    def set_arm(self, arm, path=()):
        self.arm_pub.publish(String(data=arm))
        self.path_pub.publish(self.path_msg(path) if len(path) >= 2 else NavPath())
        self.wait(0.5)

    def send(self, path):
        """Nav2에 맡긴다: 운반은 목표, 청소는 줄."""
        if "lanes" in self.spec:
            g = FollowPath.Goal()
            g.path, g.controller_id, g.goal_checker_id = self.path_msg(path), self.cfg["nav_controller"], "general_goal_checker"
            return self.ask(self.follow, g)
        g = NavigateToPose.Goal()
        p = self.cfg["goal"]
        g.pose = self.pose_msg(p["x"], p["y"], math.radians(p["yaw_deg"]))
        return self.ask(self.nav, g)

    def leg(self, arm, repeat):
        cfg, self.person = self.cfg, None
        self.set_arm("nav")
        path = None
        if "lanes" in self.spec:
            path = self.route(repeat)
            a, b = path[0], path[1]
            cfg["start"] = {"x": a[0], "y": a[1], "yaw_deg": math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))}
        for _ in range(3):
            if self.teleport_to_start():
                break
        else:
            raise RuntimeError("the robot did not get to the start")
        self.wait(cfg["settle_s"])  # AMCL이 옮긴 자리에서 자리 잡게
        path = path or self.route(repeat)
        self.set_arm(arm, path)
        self.hit, self.progress = None, sc.Progress(path)
        self.person = sc.PEOPLE[self.spec["person"]](sc.draw(self.scenario, repeat, cfg["seed"]), path)
        self.rec = self.new_rec()
        t0, wall0, sends, handle, res, status = self.now(), time.monotonic(), 0, None, None, "timeout"
        while rclpy.ok() and self.now() - t0 < cfg["leg_timeout_s"]:
            if arm not in gate.OWN and (res is None or res.done()):
                if res is not None and res.result().status == bn.GoalStatus.STATUS_SUCCEEDED and sends > 20:
                    break
                handle = self.send(path)
                res = None if handle is None else handle.get_result_async()
                sends += 1
                if res is None:
                    self.wait(0.5)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.now() - self.logged > 2.0:
                raise RuntimeError("the gate node is silent")
            if self.hit is not None:
                status = self.hit
                break
            if (math.dist(self.robot, path[-1]) <= cfg["arrive_m"]
                    and self.progress.cum[-1] - self.progress.cum[self.progress.k] <= 0.15):
                status = "ok"
                break
        t1 = self.now()
        rec, self.rec, self.person = self.rec, None, None
        self.set_arm("nav")
        if handle is not None and not res.done():
            cancel = handle.cancel_goal_async()
            while rclpy.ok() and not cancel.done():
                rclpy.spin_once(self, timeout_sec=0.05)
        rec.update({"scenario": self.scenario, "controller": arm, "repeat": repeat, "status": status, "t_start": t0, "t_end": t1,
                    "wall_s": time.monotonic() - wall0, "sends": sends, "path": path, "pose_errors": self.pose_errors,
                    "draw": vars(sc.draw(self.scenario, repeat, cfg["seed"]))})
        (self.out / f"{self.scenario}_{arm}_{repeat}.json").write_text(json.dumps(rec), encoding="utf-8")
        self.get_logger().info(f"leg {self.scenario} {arm} {repeat}: {status} {t1 - t0:.1f} s, wall {rec['wall_s']:.0f} s, sends {sends}")


def free_mb():
    rows = dict(line.split(":") for line in Path("/proc/meminfo").read_text().splitlines())
    return int(rows["MemAvailable"].split()[0]) // 1024


def helpers(ns, seed):
    """관문 노드와 카메라 대역. 우리 프로세스의 자식이라 run_bench.sh가 BENCH_RUN으로 함께 정리한다."""
    ros = ["--ros-args", "-r", f"__ns:=/{ns}", "-p", "use_sim_time:=true"]
    return [subprocess.Popen([sys.executable, str(HERE / "gate_node.py"), *ros, "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"]),
            subprocess.Popen([sys.executable, str(ROOT / "tools" / "vision_stand_in" / "person_detections.py"), *ros, "-p", f"seed:={seed}"])]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--repeats", type=int)
    ap.add_argument("--controllers", nargs="+", help="방식들 (gate.ARMS)")
    a = ap.parse_args(argv)
    cfg = load(a.config)
    arms = a.controllers or cfg["arms"]
    if set(arms) - set(gate.ARMS):
        raise SystemExit(f"unknown arms {set(arms) - set(gate.ARMS)}")
    children = helpers(cfg["robot"], cfg["seed"])
    rclpy.init()
    node = PersonBench(cfg, a.scenario, a.out)
    try:
        end = time.monotonic() + 60
        while not node.logged:
            if time.monotonic() > end or any(c.poll() is not None for c in children):
                raise SystemExit("the gate node did not start")
            rclpy.spin_once(node, timeout_sec=0.1)
        node.spawn()
        first = int(os.environ.get("BENCH_FIRST", "0"))
        for r in range(first, a.repeats or cfg["repeats"]):
            for arm in mt.run_order(r, arms):
                if (node.out / f"{a.scenario}_{arm}_{r}.json").exists():
                    continue  # 끊긴 묶음을 잇는다
                if free_mb() < cfg["min_free_mb"]:
                    print(f"bench {a.scenario}: {free_mb()} MB free, start Gazebo again", flush=True)
                    return
                node.leg(arm, r)
        print(f"bench {a.scenario}: done", flush=True)
    finally:
        for c in children:
            c.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
