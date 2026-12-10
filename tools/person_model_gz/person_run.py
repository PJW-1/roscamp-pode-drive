#!/usr/bin/env python3
"""사람 모형 Gazebo 판: 떠 있는 one_pode 한 대에서 칸 하나의 판을 이어 돈다(run_person_gz.sh가 부른다).
  person_run.py --cell p_stay_rpp --out ROOT [--trials N]
판마다: 물체를 놓고, 로봇을 시작 자리로 옮기고(텔레포트 + initialpose), MoveTo를 보내고, 장면 사건
(비키기 · 지우기 · 비전 끊기)을 일으키며 기록해 ROOT/<칸>/trial_<k>.json에 쓴다.
판마다 person_judge로 조기 종료(5절)를 본다. 종료 코드: 0 끝남, 3 조기 종료(ROOT/<칸>/EARLY_STOP), 6 같은 실패 두 번(판 전체를 멈춤),
2 준비 실패.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "nav_bench")]
import movers as mv  # noqa: E402
import person_cells as cl  # noqa: E402
import person_judge as pj  # noqa: E402

GZ_PY = ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
         "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python")
TRUTH_DT = 0.02  # Gazebo 참 자세 50 Hz
TICK_S = 0.05
MARKER_PERIOD_S = 1.0
HEARTBEAT_PERIOD_S = 0.5
# Gazebo 서비스 응답이 0.5 s를 넘을 때가 있다(12-10 셋째 시도): 장면 호출도 텔레포트와 같게 기다린다
TELEPORT_CALL_MS = SCENE_CALL_MS = 2000
START_TOL_M, START_TOL_DEG = 0.03, 5.0
AMCL_TOL_M, AMCL_WAIT_S = 0.03, 10.0
SETTLE_S = 2.0
WARM_UP_S = 60.0  # 첫 판 전 준비(벽시계): gz 자세 · initialpose 구독자 · 예비 텔레포트 뒤 AMCL
MODEL = "person_model"
RUN_ENV = "PERSON_GZ_RUN"


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def route_poses(route, step=0.05):
    """경로를 step 간격 (x, y, yaw)로."""
    out = []
    for a, b in zip(route, route[1:], strict=False):
        n = max(1, int(math.dist(a, b) / step))
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, yaw)
                for k in range(n)]
    a, b = route[-2], route[-1]
    return out + [(b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0]))]


class Heartbeat:
    """판 노드 spin과 따로 도는 heartbeat. gz 호출이 판 노드를 붙잡아도 로봇 이동이
    HEARTBEAT_LOST로 끊기지 않게 한다(시뮬 heartbeat_timeout_s 1.5 s)."""

    def __init__(self, beat, period_s: float = HEARTBEAT_PERIOD_S):
        self._beat, self._period = beat, period_s
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            try:
                self._beat()
            except Exception:  # noqa: BLE001  끝날 때 rclpy가 먼저 닫혀도 조용히
                pass
            self._stop.wait(self._period)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


def call_while(call, idle):
    """call을 따로 된 스레드에서 부르고, 끝날 때까지 idle을 되풀이한다(판 노드 spin).
    gz 서비스 응답이 늦어도 상태 · cmd · 시계 받기가 멈추지 않게 한다. 예외는 부른 쪽으로 넘긴다."""
    box = {}

    def run():
        try:
            box["out"] = call()
        except BaseException as error:  # noqa: BLE001  부른 쪽에서 다시 던진다
            box["error"] = error
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    while thread.is_alive():
        idle()
    thread.join()
    if "error" in box:
        raise box["error"]
    return box["out"]


def wall_limit(sim_s: float) -> float:
    """시뮬 시간 기다림의 벽시계 상한. 시뮬 시계가 멈춰도(Gazebo 죽음) 끝나게 한다."""
    return max(10.0, 5.0 * sim_s)


def fresh_amcl_error(amcl, amcl_seq, truth_xy, after):
    """AMCL 자세와 참 자세 사이 거리. amcl_seq(받은 순번)가 after(initialpose를 보낼 때의
    순번)보다 클 때만 센다(시계가 멈춰도 지난 값을 세지 않게). 아니면 None."""
    if amcl is None or amcl_seq is None or truth_xy is None or amcl_seq <= after:
        return None
    return math.dist(amcl, truth_xy)


def not_ready(gz_seen: bool, init_subs: int, at_start: bool, amcl_err) -> str:
    """첫 판 전 준비가 안 된 단계. 빈 문자열이면 준비됨(판으로 세지 않는다)."""
    if not gz_seen:
        return "gz pose"
    if init_subs <= 0:
        return "initialpose subscriber"
    if not at_start:
        return "at start"
    if amcl_err is None or amcl_err > AMCL_TOL_M:
        return "amcl"
    return ""


def stand_in_pids(tag: str) -> list[int]:
    """이 판 묶음(RUN_ENV=tag)의 vision_stand_in 프로세스. PID로만 다룬다."""
    out = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            argv = Path(f"/proc/{entry}/cmdline").read_bytes().split(b"\0")
            env = Path(f"/proc/{entry}/environ").read_bytes().split(b"\0")
        except OSError:
            continue
        if f"{RUN_ENV}={tag}".encode() not in env:
            continue
        if any(a == b"vision_stand_in" or a.endswith(b"/vision_stand_in") for a in argv):
            out.append(int(entry))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cell", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--trials", type=int)
    ap.add_argument("--robot", default="pode1")
    ap.add_argument("--world", default="arena")
    ap.add_argument("--leg-timeout", type=float, default=150.0, help="sim s")
    args = ap.parse_args(argv)
    cell = cl.cell_by_id(args.cell)
    out = Path(args.out) / cell.id
    out.mkdir(parents=True, exist_ok=True)
    sys.path[:0] = [p for p in GZ_PY if p not in sys.path]
    import rclpy
    rclpy.init()
    run = Runner(cell, out, args)
    try:
        return run.loop(args.trials or cell.trials)
    finally:
        run.vision(True)
        run.remove_object()
        run.heartbeat.stop()
        run.destroy_node()
        rclpy.try_shutdown()


# ---- 노드 ----
def _runner_class():
    from action_msgs.msg import GoalStatus  # noqa: F401
    from ament_index_python.packages import get_package_share_directory
    from fleet_core.common.contract import load_contract, to_ros_qos
    from fleet_interfaces.action import MoveTo
    from fleet_interfaces.msg import RobotState
    from geometry_msgs.msg import Pose, Pose2D, PoseWithCovarianceStamped, Twist
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    from nav2_msgs.srv import ClearEntireCostmap
    from nav_msgs.msg import Odometry
    from nav_msgs.msg import Path as NavPath
    from rcl_interfaces.msg import Log
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Header, String
    from visualization_msgs.msg import Marker, MarkerArray

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class _Runner(Node):
        def __init__(self, cell, out, args):
            super().__init__("person_gz_run",
                             parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.cell, self.out, self.robot, self.world = cell, out, args.robot, args.world
            self.leg_timeout = args.leg_timeout
            self.tag = os.environ.get(RUN_ENV, "")
            self.rec = None
            self.gz_last = -math.inf
            self.gz_seen = False
            self.truth_now = None
            self.amcl, self.amcl_seq, self.init_seq = None, 0, math.inf
            self.stop_t = None
            self.obj_xy = None
            self.obj_on = False
            self.stopped_pids: list[int] = []
            contract = load_contract(get_package_share_directory("fleet_interfaces")
                                     + "/contract.yaml")
            ns = self.robot
            self.create_subscription(RobotState, contract.name("robot_state", pode=ns),
                                     self._on_state, to_ros_qos(contract.qos("robot_state")))
            self.create_subscription(Odometry, f"/{ns}/sim/truth", self._on_odom_truth,
                                     qos_profile_sensor_data)
            self.create_subscription(Twist, f"/{ns}/cmd_vel", self._on_cmd, 50)
            self.create_subscription(NavPath, f"/{ns}/plan", lambda m: self._on_plan(m, "plans"),
                                     10)
            self.create_subscription(NavPath, f"/{ns}/plan_kept",
                                     lambda m: self._on_plan(m, "plans_kept"), 10)
            # AMCL은 amcl_pose를 transient_local로 낸다: 마지막 값도 받는다
            self.create_subscription(PoseWithCovarianceStamped, f"/{ns}/amcl_pose",
                                     self._on_amcl, latched)
            self.create_subscription(Log, "/rosout", self._on_log,
                                     QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
            self.move = ActionClient(self, MoveTo, contract.name("move_to", pode=ns))
            self.init_pub = self.create_publisher(PoseWithCovarianceStamped, f"/{ns}/initialpose", 1)
            self.select_pub = self.create_publisher(String, f"/{ns}/controller_selector", latched)
            self.person_pub = self.create_publisher(MarkerArray, "/sim/person_markers", latched)
            self.box_pub = self.create_publisher(MarkerArray, "/sim/obstacle_markers", latched)
            beat = self.create_publisher(Header, contract.name("heartbeat"),
                                         to_ros_qos(contract.qos("heartbeat")))
            self.heartbeat = Heartbeat(lambda: beat.publish(Header(frame_id="person_gz_run")))
            self.heartbeat.start()
            self.clears = [self.create_client(ClearEntireCostmap, f"/{ns}/{c}_costmap/"
                                              f"clear_entirely_{c}_costmap")
                           for c in ("global", "local")]
            self.params_cli = self.create_client(GetParameters, f"/{ns}/pode_fsm/get_parameters")
            self.gz = GzNode()
            self.gz.subscribe(Pose_V, f"/world/{self.world}/dynamic_pose/info", self._on_gz_pose)
            self._msgs = dict(Boolean=Boolean, EntityFactory=EntityFactory, Entity=Entity,
                              Pose_V=Pose_V, MoveTo=MoveTo, Pose2D=Pose2D, Pose=Pose,
                              Marker=Marker, MarkerArray=MarkerArray, String=String,
                              PoseWithCovarianceStamped=PoseWithCovarianceStamped,
                              ClearEntireCostmap=ClearEntireCostmap, GetParameters=GetParameters)
            self.marker_t = -math.inf

        # ---- 시간 ----
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def wait(self, sim_s):
            end, wall = self.now() + sim_s, time.monotonic() + wall_limit(sim_s)
            while rclpy_ok() and self.now() < end and time.monotonic() < wall:
                self.spin(TICK_S)

        def spin(self, timeout):
            import rclpy
            rclpy.spin_once(self, timeout_sec=timeout)
            self._scene(self.now())

        # ---- 받기 ----
        def _on_gz_pose(self, msg):
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            for p in msg.pose:
                if p.name == self.robot:
                    self.gz_seen = True
                    self.truth_now = (t, p.position.x, p.position.y, yaw_of(p.orientation))
                    rec = self.rec  # 다른 스레드: 한 번만 읽는다
                    if rec is not None and t - self.gz_last >= TRUTH_DT - 1e-6:
                        self.gz_last = t
                        rec["truth"].append(list(self.truth_now))
                    return

        def _on_odom_truth(self, msg):
            if self.gz_seen:
                return
            p = msg.pose.pose
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.truth_now = (t, p.position.x, p.position.y, yaw_of(p.orientation))
            if self.rec is not None:
                self.rec["truth"].append(list(self.truth_now))
                self.rec["truth_source"] = "sim/truth 30 Hz"

        def _on_cmd(self, msg):
            if self.rec is not None:
                self.rec["cmd"].append([self.now(), msg.linear.x, msg.angular.z])

        def _on_state(self, msg):
            if self.rec is not None:
                self.rec["states"].append([self.now(), msg.state, msg.obstacle_kind,
                                           msg.obstacle_x, msg.obstacle_y])

        def _on_plan(self, msg, key):
            if self.rec is not None and msg.poses:
                self.rec[key].append([self.now(), [[q.pose.position.x, q.pose.position.y]
                                                   for q in msg.poses]])

        def _on_amcl(self, msg):
            p = msg.pose.pose.position
            self.amcl, self.amcl_seq = (p.x, p.y), self.amcl_seq + 1

        def _on_log(self, msg):
            if "pode_fsm" not in msg.name or not msg.msg.startswith("PERSON_"):
                return
            t = self.now()
            if self.rec is not None:
                self.rec["logs"].append([t, msg.stamp.sec + msg.stamp.nanosec * 1e-9, msg.msg])
                if self.stop_t is None and msg.msg.startswith("PERSON_STOP "):
                    self.stop_t = t

        # ---- 물체 ----
        def gz_call(self, service, req, req_t, timeout_ms=3000):
            import rclpy
            w = time.monotonic()
            # 응답을 기다리는 동안에도 받기를 계속한다(장면 루프는 콜백 밖이라 다시 spin해도 된다)
            ok, rep = call_while(
                lambda: self.gz.request(f"/world/{self.world}/{service}", req, req_t,
                                        self._msgs["Boolean"], timeout_ms),
                lambda: rclpy.spin_once(self, timeout_sec=0.01))
            if self.rec is not None:  # 판 안 호출은 걸린 시간을 남긴다(원인 기록)
                self.rec["events"].setdefault("gz_calls", []).append(
                    [self.now(), service, bool(ok and rep.data),
                     round((time.monotonic() - w) * 1000.0, 1)])
            return ok and rep.data

        def spawn_object(self):
            kind = self.cell.scene.obj
            if kind is None:
                return True
            shape, size = cl.obj_shape(kind)
            m = mv.Mover(MODEL, shape, tuple(size), (self.cell.scene.obj_xy,), 0.0)
            req = self._msgs["EntityFactory"]()
            req.sdf = mv.sdf(m)
            req.pose.position.x, req.pose.position.y = self.cell.scene.obj_xy
            if not self.gz_call("create", req, self._msgs["EntityFactory"]):
                return False
            self.obj_xy, self.obj_on = tuple(self.cell.scene.obj_xy), True
            self.send_marker()
            return True

        def move_object(self, x, y):
            req = self._msgs["Pose_V"]()
            p = req.pose.add()
            p.name = f"bench_{MODEL}"
            p.position.x, p.position.y = x, y
            p.orientation.w = 1.0
            if not self.gz_call("set_pose_vector", req, self._msgs["Pose_V"], SCENE_CALL_MS):
                self.scene_error("set_pose_vector")
                return False
            self.obj_xy = (x, y)
            self.send_marker()
            return True

        def remove_object(self):
            if not self.obj_on:
                return True
            req = self._msgs["Entity"]()
            req.name, req.type = f"bench_{MODEL}", self._msgs["Entity"].MODEL
            if not self.gz_call("remove", req, self._msgs["Entity"], SCENE_CALL_MS):
                self.scene_error("remove")
                return False
            self.obj_on = False
            self.send_marker()
            return True

        # 장면 사건이 Gazebo에서 안 됐다: 판은 G0(판정할 수 없음)
        def scene_error(self, what):
            rec = self.rec
            if rec is not None:
                rec["scene_errors"] += 1
                rec["events"].setdefault("errors", []).append([self.now(), what])
            self.get_logger().error(f"Gazebo {what} failed")

        def send_marker(self):
            Marker, MarkerArray = self._msgs["Marker"], self._msgs["MarkerArray"]
            kind = self.cell.scene.obj
            if kind is None:
                return
            pub = self.person_pub if kind == "person" else self.box_pub
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            if not self.obj_on:
                m.action = Marker.DELETEALL
                pub.publish(MarkerArray(markers=[m]))
                return
            _, size = cl.obj_shape(kind)
            m.ns, m.id, m.action = ("persons" if kind == "person" else "obstacles"), 0, Marker.ADD
            m.pose.position.x, m.pose.position.y = self.obj_xy
            m.pose.orientation.w = 1.0
            if kind == "person":
                m.type = Marker.CYLINDER
                m.scale.x = m.scale.y = 2 * size[0]
                m.scale.z = size[1]
            else:
                m.type = Marker.CUBE
                m.scale.x, m.scale.y, m.scale.z = size
            m.pose.position.z = m.scale.z / 2
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.4, 0.1, 1.0
            pub.publish(MarkerArray(markers=[m]))
            self.marker_t = self.now()

        # ---- 비전 대역 끄고 켜기: 프로세스를 멈추고(SIGSTOP) 되살린다(SIGCONT) ----
        def vision(self, on: bool):
            if on:
                for pid in self.stopped_pids:
                    try:
                        os.kill(pid, signal.SIGCONT)
                    except OSError:
                        pass
                self.stopped_pids = []
                return True
            pids = stand_in_pids(self.tag) if self.tag else []
            for pid in pids:
                os.kill(pid, signal.SIGSTOP)
            self.stopped_pids = pids
            return bool(pids)

        # ---- 장면 사건 ----
        def _scene(self, t):
            if self.rec is None:
                return
            s, ev = self.cell.scene, self.rec["events"]
            if self.stop_t is not None:
                if s.motion == cl.LEAVE and t >= self.stop_t + cl.LEAVE_AFTER_S \
                        and ev.get("leave_end") is None:
                    if ev.get("leave_start") is None:
                        ev["leave_start"], self.leave_t = t, t
                    dy = cl.LEAVE_MPS * max(0.0, t - self.leave_t)
                    self.leave_t = t
                    y = min(self.obj_xy[1] + dy, cl.LEAVE_TO[1])
                    if self.move_object(cl.LEAVE_TO[0], y) and y >= cl.LEAVE_TO[1]:
                        ev["leave_end"] = t
                if s.motion == cl.REMOVE and "remove_tried" not in ev \
                        and t >= self.stop_t + cl.REMOVE_AFTER_S:
                    ev["remove_tried"] = t
                    if self.remove_object():
                        ev["model_removed"] = t
                if s.motion == cl.VISION_CUT and "vision_cut_pids" not in ev \
                        and t >= self.stop_t + cl.CUT_AFTER_S:
                    # 멈춘 프로세스가 없으면 끊긴 것이 아니다: 시각을 적지 않는다
                    ev["vision_cut_pids"] = len(self.stopped_pids) if self.vision(False) else 0
                    if ev["vision_cut_pids"]:
                        ev["vision_cut"] = t
                    else:
                        self.scene_error("vision cut (no stand-in process)")
            if s.obj is not None:
                track = self.rec["object_track"]
                if not track or t - track[-1][0] >= TICK_S - 1e-6:
                    track.append([t, *(self.obj_xy if self.obj_on else (None, None))])
            if self.obj_on and t - self.marker_t >= MARKER_PERIOD_S:
                self.send_marker()

        # ---- 로봇 되돌리기 ----
        def teleport(self):
            x, y, yaw = self.cell.scene.start
            z, w = quat(yaw)
            req = self._msgs["Pose_V"]()
            p = req.pose.add()
            p.name = self.robot
            p.position.x, p.position.y, p.position.z = x, y, 0.01
            p.orientation.z, p.orientation.w = z, w
            if not self.gz_call("set_pose_vector", req, self._msgs["Pose_V"], TELEPORT_CALL_MS):
                return False
            init = self._msgs["PoseWithCovarianceStamped"]()
            init.header.frame_id = "map"
            init.pose.pose.position.x, init.pose.pose.position.y = x, y
            init.pose.pose.orientation.z, init.pose.pose.orientation.w = z, w
            init.pose.covariance[0] = init.pose.covariance[7] = 0.0025
            init.pose.covariance[35] = 0.01
            self.init_seq = self.amcl_seq
            for _ in range(3):
                init.header.stamp = self.get_clock().now().to_msg()
                self.init_pub.publish(init)
                self.wait(0.5)
            for cli in self.clears:
                if cli.wait_for_service(timeout_sec=2.0):
                    cli.call_async(self._msgs["ClearEntireCostmap"].Request())
            self.wait(SETTLE_S)
            return self.at_start()

        def at_start(self):
            if self.truth_now is None:
                return False
            x, y, yaw = self.cell.scene.start
            dyaw = abs((self.truth_now[3] - yaw + math.pi) % (2 * math.pi) - math.pi)
            return math.dist(self.truth_now[1:3], (x, y)) <= START_TOL_M and \
                math.degrees(dyaw) <= START_TOL_DEG

        def warm_up(self) -> str:
            """첫 판 전 예비 텔레포트(기록 안 함). 막 뜬 노드의 첫 호출 · 첫 initialpose가
            빠져 첫 판이 G0가 되던 것을 막는다(12-10 첫 시도). 못 되면 그 단계 이름."""
            end, why = time.monotonic() + WARM_UP_S, "gz pose"
            while time.monotonic() < end:
                at = False
                if self.gz_seen and self.init_pub.get_subscription_count() > 0:
                    at = self.teleport()
                    t = self.now()
                    while self.now() - t < AMCL_WAIT_S and time.monotonic() < end and \
                            (self.amcl_error() is None or self.amcl_error() > AMCL_TOL_M):
                        self.spin(TICK_S)
                why = not_ready(self.gz_seen, self.init_pub.get_subscription_count(), at,
                                self.amcl_error())
                if not why:
                    return ""
                self.spin(0.5)
            return why

        def amcl_error(self):
            """마지막 initialpose 뒤에 받은 AMCL 자세만 센다(지난 값으로 통과하지 않게)."""
            return fresh_amcl_error(self.amcl, self.amcl_seq,
                                    None if self.truth_now is None else self.truth_now[1:3],
                                    self.init_seq)

        # ---- pode_fsm 파라미터(기다림 · 카트) ----
        def fsm_params(self):
            names = ["person_wait_s", "person_cart_settle_s", "person_stop_m", "person_watch"]
            got = {"wait_s": 3.0, "cart_settle_s": 1.2, "stop_m": 0.65, "from": "default"}
            if not self.params_cli.wait_for_service(timeout_sec=5.0):
                return got
            fut = self.params_cli.call_async(self._msgs["GetParameters"].Request(names=names))
            end = time.monotonic() + 5.0
            while not fut.done() and time.monotonic() < end:
                self.spin(0.05)
            if not fut.done():
                return got
            vals = fut.result().values
            got.update(wait_s=vals[0].double_value, cart_settle_s=vals[1].double_value,
                       stop_m=vals[2].double_value, person_watch=vals[3].bool_value,
                       **{"from": "pode_fsm"})
            return got

        # ---- 판 하나 ----
        def goal(self):
            s, MoveTo, Pose2D = self.cell.scene, self._msgs["MoveTo"], self._msgs["Pose2D"]
            x, y, yaw = s.goal
            g = MoveTo.Goal(target_id=s.target_id, target_pose=Pose2D(x=x, y=y, theta=yaw),
                            final_goal=True, mode=self.cell.leg)
            if self.cell.leg == cl.FOLLOW_PATH:
                for px, py, pyaw in route_poses(s.route):
                    p = self._msgs["Pose"]()
                    p.position.x, p.position.y = px, py
                    p.orientation.z, p.orientation.w = quat(pyaw)
                    g.path.append(p)
            return g

        def trial(self, k, params):
            s = self.cell.scene
            self.vision(True)
            self.remove_object()
            if not self.spawn_object():
                raise RuntimeError("Gazebo did not create the object")
            start_ok = self.teleport() or self.teleport()
            t_amcl, wall = self.now(), time.monotonic() + wall_limit(AMCL_WAIT_S)
            while self.now() - t_amcl < AMCL_WAIT_S and time.monotonic() < wall and \
                    (self.amcl_error() is None or self.amcl_error() > AMCL_TOL_M):
                self.spin(TICK_S)
            shape, size = cl.obj_shape(s.obj)
            self.stop_t = None
            self.rec = {"cell": self.cell.id, "scene": s.name, "leg": self.cell.leg,
                        "ctl": self.cell.ctl, "trial": k, "layout": s.layout,
                        "start": list(s.start), "goal": list(s.goal),
                        "route": [list(p) for p in s.route], "start_ok": start_ok,
                        "amcl_start_err_m": self.amcl_error(),
                        "truth": [], "truth_source": "gz dynamic_pose 50 Hz", "cmd": [],
                        "states": [], "plans": [], "plans_kept": [], "logs": [], "events": {},
                        "object": {"kind": s.obj, "shape": shape, "size": size,
                                   "pose": [*(s.obj_xy or (0.0, 0.0)), 0.0]},
                        "object_track": [], "footprint": self.footprint,
                        "zone_rects": self.zone_rects, "params": params, "scene_errors": 0}
            self.gz_last = -math.inf
            t0, w0 = self.now(), time.monotonic()
            self.rec["t0"] = t0
            fut = self.move.send_goal_async(self.goal())
            while not fut.done() and self.now() - t0 < 10.0 and \
                    time.monotonic() - w0 < wall_limit(10.0):
                self.spin(TICK_S)
            handle = fut.result() if fut.done() else None
            result = {"done": False, "success": False, "reason": "NOT_ACCEPTED"}
            if handle is not None and handle.accepted:
                res = handle.get_result_async()
                while not res.done() and self.now() - t0 < self.leg_timeout and \
                        time.monotonic() - w0 < wall_limit(self.leg_timeout):
                    self.spin(TICK_S)
                if res.done():
                    r = res.result().result
                    result = {"done": True, "success": bool(r.success), "reason": r.reason}
                else:
                    handle.cancel_goal_async()
                    result = {"done": False, "success": False, "reason": "RUN_TIMEOUT"}
            t1, w1 = self.now(), time.monotonic()
            rec, self.rec = self.rec, None
            rec.update(t1=t1, wall_s=w1 - w0, rtf=(t1 - t0) / max(w1 - w0, 1e-6), result=result)
            self.vision(True)
            self.remove_object()
            if handle is not None and not result["done"]:
                self.wait(1.0)
            return rec

        def loop(self, want: int) -> int:
            from fleet_core.fleet_map import load_fleet_map
            from fleet_gz_sim.drive_check import load_footprint
            self.footprint = [list(p) for p in (load_footprint() or [])]
            site = load_fleet_map(self.cell.scene.layout)
            self.zone_rects = [list(r) for r in site.zones[pj.ZONE].rects]
            self.wait(1.0)
            if not self.move.wait_for_server(timeout_sec=30.0):
                self.get_logger().error("move_to server not found")
                return 2
            if self.cell.ctl == cl.MPPI:  # nav_goal 다리의 BT controller
                self.select_pub.publish(self._msgs["String"](data=cl.MPPI_CONTROLLER))
            if self.cell.scene.motion == cl.VISION_CUT and not stand_in_pids(self.tag):
                self.get_logger().error(f"no vision_stand_in with {RUN_ENV}={self.tag}")
                return 2
            why = self.warm_up()
            if why:
                self.get_logger().error(f"warm-up failed at {why}")
                return 2
            params = self.fsm_params()
            base = pj.base_mean_of(pj.load_cell(self.out.parent / cl.base_cell_id(self.cell.ctl))) \
                if (self.out.parent / cl.base_cell_id(self.cell.ctl)).is_dir() else None
            prior = pj.prior_verdicts(self.out.parent, self.cell.id, base)
            verdicts, dropped, discards, k = [], [], 0, 0
            while len(verdicts) < want:
                rec = self.trial(k, params)
                (self.out / f"trial_{k}.json").write_text(json.dumps(rec), encoding="utf-8")
                k += 1
                if pj.discarded(rec):
                    discards += 1
                    dropped.append(pj.judge_trial(rec, base))
                else:
                    verdicts.append(pj.judge_trial(rec, base))
                v = verdicts[-1] if verdicts and not pj.discarded(rec) else {}
                self.get_logger().info(f"{self.cell.id} trial {k - 1}: {rec['result']['reason']} "
                                       f"{rec['t1'] - rec['t0']:.1f} s rtf {rec['rtf']:.2f} "
                                       f"failed {pj.failed(v) if v else 'discarded'}")
                why = pj.early_stop(verdicts, discards, dropped, prior)
                if why:
                    load = Path("/proc/loadavg").read_text().strip()
                    (self.out / "EARLY_STOP").write_text(f"{why}\nloadavg {load}\n",
                                                         encoding="utf-8")
                    print(f"{self.cell.id}: early stop: {why}", flush=True)
                    return 6 if why.startswith(pj.SAME_TWICE) else 3
            print(f"{self.cell.id}: {len(verdicts)} trials, {discards} discarded", flush=True)
            return 0

    return _Runner


def rclpy_ok():
    import rclpy
    return rclpy.ok()


def Runner(cell, out, args):
    return _runner_class()(cell, out, args)


if __name__ == "__main__":
    sys.exit(main())
