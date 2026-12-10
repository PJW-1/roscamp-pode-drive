import argparse
import array
import base64
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

sys.path.insert(0, str(Path(__file__).resolve().parent))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")
sys.path[:0] = [p for p in GZ_PY if p not in sys.path]
from gz.msgs10.boolean_pb2 import Boolean  # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402

STATUS = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
          GoalStatus.STATUS_CANCELED: "CANCELED"}


# ---- 쿼터니언과 CPU ----
def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def find_pid(name: str, ns: str):
    # 같은 namespace로 Gazebo 두 판이 동시에 돌 수 있어 run_bench.sh의 BENCH_RUN이 같은 프로세스만 본다
    run = os.environ.get("BENCH_RUN")
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            argv = Path(f"/proc/{entry}/cmdline").read_bytes().split(b"\0")
            if run and f"BENCH_RUN={run}".encode() not in Path(
                    f"/proc/{entry}/environ").read_bytes().split(b"\0"):
                continue
        except OSError:
            continue
        if argv and argv[0].endswith(name.encode()) and any(ns.encode() in a for a in argv):
            return int(entry)
    return None


def cpu_seconds(pid):
    if pid is None:
        return None
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    except OSError:
        return None
    return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")


# ---- 노드 ----
class Bench(Node):
    def __init__(self, cfg, scenario, out):
        super().__init__("nav_bench", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.cfg, self.scenario, self.out = cfg, scenario, Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        ns = cfg["robot"]
        self.active = [cfg["movers"][n] for n in cfg["scenarios"][scenario]]
        self.travelled = {m.name: 0.0 for m in self.active}
        self.poses = {m.name: self._park(i) for i, m in enumerate(self.active)}
        self.moving = False
        self.pose_errors = 0
        self.robot = None
        self.robot_yaw = None
        self.rec = None
        self.last_t = None
        self.gz = GzNode()
        self.world = cfg["world"]
        # 장면 선택(기본 끔): 길 유지 기록(plan_kept + 길 유지 노드 로그 줄), 서 있는 장애물을 판 사이에도 둠
        self.record_kept = bool(cfg.get("record_kept", False))
        self.static_always = bool(cfg.get("static_always", False))
        self.keep_logger = f"{ns}.plan_keep"
        # 장면 선택(기본 끔): costmap 칸 값과 그때의 몸 다각형(같은 프레임). {"costmap": 토픽, "footprint": 토픽}
        self.record_costmap = dict(cfg.get("record_costmap") or {})
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.select_pub = self.create_publisher(String, f"/{ns}/controller_selector", latched)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, f"/{ns}/initialpose", 1)
        self.resets = 0
        self.create_subscription(Odometry, f"/{ns}/sim/truth", self._on_truth,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, f"/{ns}/cmd_vel", self._on_cmd, 50)
        self.create_subscription(LaserScan, f"/{ns}/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(NavPath, f"/{ns}/plan", self._on_plan, 10)
        # controller가 받는 경로(pode_plan_keep)와 TimingShim 호출 시각(MPPI 후보만 냄)
        self.create_subscription(NavPath, f"/{ns}/plan_kept", self._on_kept, 10)
        for ctl in cfg["controllers"]:
            self.create_subscription(Float32, f"/{ns}/{ctl}/compute_ms",
                                     lambda m, c=ctl: self._on_compute(c, m), 50)
        if self.record_kept:
            self.create_subscription(Log, "/rosout", self._on_rosout, 100)
        if self.record_costmap:
            self.create_subscription(OccupancyGrid, f"/{ns}/{self.record_costmap['costmap']}",
                                     self._on_costmap, latched)
            self.create_subscription(PolygonStamped, f"/{ns}/{self.record_costmap['footprint']}",
                                     self._on_footprint, 10)
        self.nav = ActionClient(self, NavigateToPose, f"/{ns}/navigate_to_pose")
        self.create_timer(0.05, self._tick)
        self.ctl_pid = find_pid("controller_server", f"/{ns}")
        self.get_logger().info(f"controller_server pid {self.ctl_pid}")

    def _park(self, i):
        return (self.cfg["park"]["x"] + 0.5 * i, self.cfg["park"]["y"], 0.0)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spawn(self):
        for m in self.active:
            req = EntityFactory()
            req.sdf = mv.sdf(m)
            x, y, _ = self.poses[m.name]
            req.pose.position.x, req.pose.position.y = x, y
            ok, rep = self.gz.request(f"/world/{self.world}/create", req, EntityFactory,
                                      Boolean, 5000)
            self.get_logger().info(f"spawn {m.name}: {ok and rep.data}")
            if not (ok and rep.data):
                raise RuntimeError(f"Gazebo did not create mover {m.name}")

    def push_poses(self):
        if not self.active:
            return
        req = Pose_V()
        for m in self.active:
            x, y, yaw = self.poses[m.name]
            p = req.pose.add()
            p.name = f"bench_{m.name}"
            p.position.x, p.position.y = x, y
            p.orientation.z, p.orientation.w = quat(yaw)
        ok, rep = self.gz.request(f"/world/{self.world}/set_pose_vector", req, Pose_V, Boolean, 500)
        if not (ok and rep.data):
            self.pose_errors += 1

    def place(self, on: bool):
        for i, m in enumerate(self.active):
            self.travelled[m.name] = 0.0
            stay = self.static_always and m.speed == 0.0  # 서 있는 장애물은 치우지 않는다
            self.poses[m.name] = mv.pose_at(m, 0.0) if on or stay else self._park(i)
        self.moving = on
        self.push_poses()

    def _tick(self):
        t = self.now()
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        if self.moving and dt > 0:
            for m in self.active:
                self.travelled[m.name] = mv.step(m, self.travelled[m.name], dt, self.robot,
                                                 self.poses[m.name])
                self.poses[m.name] = mv.pose_at(m, self.travelled[m.name])
            self.push_poses()
        if self.rec is not None and self.active:
            self.rec["movers"].append([t] + [list(self.poses[m.name]) for m in self.active])

    def _on_truth(self, msg):
        p = msg.pose.pose.position
        self.robot = (p.x, p.y)
        self.robot_yaw = yaw_of(msg.pose.pose.orientation)
        if self.rec is not None:
            self.rec["truth"].append([self.now(), p.x, p.y, yaw_of(msg.pose.pose.orientation)])

    def _on_cmd(self, msg):
        if self.rec is not None:
            self.rec["cmd"].append([self.now(), msg.linear.x, msg.angular.z])

    def _on_plan(self, msg):
        if self.rec is not None and msg.poses:
            pts = [[q.pose.position.x, q.pose.position.y] for q in msg.poses]
            self.rec["plans"].append([self.now(), pts])

    def _on_kept(self, msg):
        if self.rec is not None and msg.poses:
            pts = [[q.pose.position.x, q.pose.position.y] for q in msg.poses]
            self.rec["kept"].append([self.now(), pts])
            if self.record_kept:
                self.rec["kept_plans"].append([self.now(), pts])

    def _on_rosout(self, msg):
        # 길 유지 노드의 판단 줄("kept the route" · "changed the route")만 남긴다
        if (self.rec is not None and msg.name == self.keep_logger
                and msg.msg.startswith(("kept the route", "changed the route"))):
            self.rec["keep_log"].append([self.now(), msg.msg])

    def _on_costmap(self, msg):
        # [시각, 프레임, 원점 x, y, 칸 m, 가로, 세로, 칸 값(int8, base64)]. 값 100 = 치명, -1 = 모름
        if self.rec is not None:
            info = msg.info
            data = base64.b64encode(array.array("b", msg.data).tobytes()).decode()
            self.rec["costmaps"].append([self.now(), msg.header.frame_id, info.origin.position.x,
                                         info.origin.position.y, info.resolution, info.width,
                                         info.height, data])

    def _on_footprint(self, msg):
        if self.rec is not None:
            pts = [[q.x, q.y] for q in msg.polygon.points]
            self.rec["footprints"].append([self.now(), msg.header.frame_id, pts])

    def _on_compute(self, ctl, msg):
        if self.rec is not None:
            self.rec["compute"].append([self.now(), ctl, msg.data])

    def _on_scan(self, msg):
        if self.rec is not None:
            valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
            self.rec["scan_min"].append([self.now(), min(valid) if valid else None])

    def wait(self, sim_s):
        end = self.now() + sim_s
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def select(self, name):
        self.select_pub.publish(String(data=name))
        self.wait(self.cfg["settle_s"])

    def go(self, pose, timeout_s):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = pose["x"], pose["y"]
        z, w = quat(math.radians(pose["yaw_deg"]))
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = z, w
        if not self.nav.wait_for_server(timeout_sec=30.0):
            return "NO_SERVER", self.now(), self.now()
        sent = self.now()
        future = self.nav.send_goal_async(goal)
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        handle = future.result()
        if not handle.accepted:
            return "REJECTED", sent, self.now()
        result = handle.get_result_async()
        while rclpy.ok() and not result.done() and self.now() - sent < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result.done():
            cancel = handle.cancel_goal_async()
            while rclpy.ok() and not cancel.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            self.wait(1.0)
            return "TIMEOUT", sent, self.now()
        return STATUS.get(result.result().status, str(result.result().status)), sent, self.now()

    def leg(self, controller, repeat, leg=None, chained=False):
        cfg = self.cfg
        leg = leg or {"name": "", "start": cfg["start"], "goal": cfg["goal"]}
        start, goal = leg["start"], leg["goal"]
        self.pose_errors = 0
        self.place(False)
        self.select(controller)
        if leg.get("teleport"):
            # 정확한 출발 자세가 필요한 장면(예: e3_side): 매번 옮긴다
            replaced = True
            self.teleport_to(start)
        elif chained:
            # 앞 구간이 끝난 자리에서 그대로 출발(실물 laps.sh처럼)
            replaced = False
        else:
            replaced = self.start_off(start)
            if replaced:
                self.teleport_to(start)
        start_pose = self.pose()
        start_ok = chained or not self.start_off(start)
        self.place(True)
        self.wait(0.5)
        self.rec = self.new_rec()
        cpu0, wall0, clock0 = cpu_seconds(self.ctl_pid), time.monotonic(), time.time()
        status, t0, t1 = self.go(goal, cfg["leg_timeout_s"])
        retried = False
        if status == "ABORTED" and t1 - t0 < cfg["flake_s"] and not self._moved(self.rec):
            retried = True
            self.rec = self.new_rec()
            self.place(True)
            self.wait(0.5)
            cpu0, wall0, clock0 = cpu_seconds(self.ctl_pid), time.monotonic(), time.time()
            status, t0, t1 = self.go(goal, cfg["leg_timeout_s"])
        cpu1, wall1, clock1 = cpu_seconds(self.ctl_pid), time.monotonic(), time.time()
        rec, self.rec = self.rec, None
        self.place(False)
        static = [m.name for m in self.active if m.speed == 0.0]
        if static:
            self.place_static()
        rec.update({"scenario": self.scenario, "controller": controller, "repeat": repeat,
                    "status": status, "t_start": t0, "t_end": t1, "retried": retried,
                    "pose_errors": self.pose_errors, "start_pose": start_pose,
                    "replaced": replaced, "start_ok": start_ok, "chained": chained,
                    "leg": leg["name"], "start_cfg": start, "goal": goal,
                    "movers_names": [m.name for m in self.active],
                    "cpu_s": None if cpu0 is None or cpu1 is None else cpu1 - cpu0,
                    "wall_s": wall1 - wall0, "wall_t0": clock0, "wall_t1": clock1,
                    "ctl_pid": self.ctl_pid})
        tag = f"{self.scenario}_{leg['name']}" if leg["name"] else self.scenario
        name = f"{tag}_{controller}_{repeat}.json"
        (self.out / name).write_text(json.dumps(rec), encoding="utf-8")
        self.get_logger().info(f"leg {name}: {status} {t1 - t0:.1f} s")
        return status

    def new_rec(self):
        rec = {"truth": [], "cmd": [], "scan_min": [], "movers": [], "plans": [], "kept": [],
               "compute": []}
        if self.record_kept:
            rec.update(kept_plans=[], keep_log=[])
        if self.record_costmap:
            rec.update(costmaps=[], footprints=[])
        return rec

    def pose(self):
        return None if self.robot is None else [*self.robot, self.robot_yaw]

    def start_off(self, start=None):
        pose = self.pose()
        start = start or self.cfg["start"]
        return pose is None or mt.pose_off(pose, start, self.cfg["start_tol_m"],
                                           self.cfg["start_tol_deg"])

    def _moved(self, rec):
        pts = [p[1:3] for p in rec["truth"]]
        return bool(pts) and max(math.dist(pts[0], p) for p in pts) > 0.02

    def place_static(self):
        for m in self.active:
            if m.speed == 0.0:
                self.poses[m.name] = mv.pose_at(m, 0.0)
        self.push_poses()

    def back(self, start=None):
        start = start or self.cfg["start"]
        # 돌아가기는 재지 않는다. back_controller가 없으면 목록의 첫 controller
        self.select(self.cfg.get("back_controller") or self.cfg["controllers"][0])
        for _ in range(3):
            status, t0, t1 = self.go(start, self.cfg["leg_timeout_s"])
            if status == "SUCCEEDED":
                return True
            self.get_logger().warn(f"back to the start: {status} after {t1 - t0:.1f} s")
        return self.teleport_to(start)

    def teleport_to_start(self):
        return self.teleport_to(self.cfg["start"])

    def teleport_to(self, st):
        z, w = quat(math.radians(st["yaw_deg"]))
        req = Pose_V()
        p = req.pose.add()
        p.name = self.cfg["robot"]
        p.position.x, p.position.y, p.position.z = st["x"], st["y"], 0.01
        p.orientation.z, p.orientation.w = z, w
        ok, rep = self.gz.request(f"/world/{self.world}/set_pose_vector", req, Pose_V, Boolean,
                                  2000)
        if not (ok and rep.data):
            return False
        init = PoseWithCovarianceStamped()
        init.header.frame_id = "map"
        init.pose.pose.position.x, init.pose.pose.position.y = st["x"], st["y"]
        init.pose.pose.orientation.z, init.pose.pose.orientation.w = z, w
        init.pose.covariance[0] = init.pose.covariance[7] = 0.0025
        init.pose.covariance[35] = 0.01
        for _ in range(3):
            init.header.stamp = self.get_clock().now().to_msg()
            self.init_pub.publish(init)
            self.wait(1.0)
        self.resets += 1
        self.get_logger().warn(f"teleported to the start (reset {self.resets})")
        return not self.start_off(st)


# ---- 실행 ----
def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--repeats", type=int)
    ap.add_argument("--controllers", nargs="+", help="replaces the config list (first drives back)")
    args = ap.parse_args(argv)
    cfg = mv.load(args.config)
    if args.controllers:
        cfg["controllers"] = list(args.controllers)
    repeats = args.repeats or cfg["repeats"]
    rclpy.init()
    node = Bench(cfg, args.scenario, args.out)
    node.wait(1.0)
    node.spawn()
    node.place(False)
    legs = mv.legs_of(cfg)
    done = 0
    try:
        for r in range(repeats):
            order = mt.run_order(r, cfg["controllers"])
            for ctl in order:
                prev_ok = False
                for leg in legs:
                    chained = bool(leg.get("chain")) and prev_ok
                    if leg.get("chain") and not prev_ok and not leg.get("teleport"):
                        # 앞 구간이 실패했으면 이 구간 출발점으로 먼저 돌아간다(재지 않음)
                        node.back(leg["start"])
                    prev_ok = node.leg(ctl, r, leg, chained) == "SUCCEEDED"
                first = legs[0]
                if not first.get("teleport") and not node.back(first["start"]):
                    node.get_logger().error("could not return or reset to the start, stop")
                    raise SystemExit(2)
            done += 1
    finally:
        node.select(cfg["controllers"][0])
        print(f"bench {args.scenario}: {done}/{repeats} repeats, {node.resets} resets", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
