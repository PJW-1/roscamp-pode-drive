#!/usr/bin/env python3
"""한 장면: scene.py <drop|clear|back_box|back_clear|control|back_drop|back_far> <판 폴더>. README 1절 · 5절. 판정은 judge.json"""
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from fleet_core.common.contract import load_contract, to_ros_qos
from fleet_gz_sim.launch_parts import WORLD
from fleet_gz_sim.obstacles import Obstacle, reply_ok, spawn_argv
from fleet_gz_sim.quaternion import yaw_of
from fleet_interfaces.action import MoveTo, Retreat
from fleet_interfaces.msg import RobotState
from fleet_interfaces.srv import SetMode
from geometry_msgs.msg import Pose, Pose2D
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Header

SCENE, OUT, NS = sys.argv[1], Path(sys.argv[2]), "pode1"
SIZE = (0.10, 0.10, 0.25)
START = ((1.60, 0.887), (1.35, 0.887))
DROP_AHEAD, DROP_AFTER, BACK_GAP, RTF_MIN = 0.38, 0.03, 0.10, 0.9
ROW_GAP_S = 0.2  # 참 자세 기록이 이보다 길게 비면 그 사이의 접촉을 못 보므로 무효
BACK_M = {"back_box": 0.15, "back_clear": 0.10, "back_drop": 0.15, "back_far": 0.15}  # 0.15 = 에이전트 후진의 상한
P = "ros__parameters"
SRC = Path(os.environ["SRC"])
LOCAL = yaml.safe_load((SRC / "pode/pode_nav_config/params/nav2_params.yaml").read_text())[
    "local_costmap"]["local_costmap"][P]
BODY = yaml.safe_load(LOCAL["footprint"])
REAR = min(x for x, _ in BODY)
WANT = {"controller_server": {"FollowPath.use_collision_detection": False,
                              "FollowPathGuarded.use_collision_detection": True,
                              "FollowPathGuarded.max_allowed_time_to_collision_up_to_carrot": 1.0,
                              "FollowPathGuarded.desired_linear_vel": 0.12,
                              "FollowPathGuarded.plugin": "pode_rpp_center::CenterShim",
                              "progress_checker.plugin": "nav2_controller::PoseProgressChecker",
                              "progress_checker.movement_time_allowance": 3.0},
        "planner_server": {"GridBased.plugin": "nav2_smac_planner::SmacPlanner2D"},
        "pode_fsm": {"guarded_controller_id": "FollowPathGuarded"}}


def seg_gap(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / (vx * vx + vy * vy)))
    return math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy)


def gap(pose, box):
    """몸 다각형과 상자(축에 나란한 네모)의 간격. 겹치면 0."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    body = [(x + c * u - s * v, y + s * u + c * v) for u, v in BODY]
    hx, hy = SIZE[0] / 2, SIZE[1] / 2
    rect = [(box[0] + i * hx, box[1] + j * hy) for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    for a, b in ((body, rect), (rect, body)):  # 볼록 다각형: 나누는 축이 없으면 겹친다
        for i in range(len(a)):
            ex, ey = a[i][0] - a[i - 1][0], a[i][1] - a[i - 1][1]
            pa, pb = ([ey * q[0] - ex * q[1] for q in poly] for poly in (a, b))
            if max(pa) < min(pb) or max(pb) < min(pa):
                return min(min(seg_gap(p, u[i - 1], u[i]) for p in v for i in range(len(u)))
                           for u, v in ((body, rect), (rect, body)))
    return 0.0


class Scene(Node):
    def __init__(self):
        super().__init__("agent_guard_scene")
        c = load_contract(get_package_share_directory("fleet_interfaces") + "/contract.yaml")
        self.truth = self.state = None
        self.rows, self.box, self.maps = [], None, []
        self.create_subscription(Costmap, f"/{NS}/local_costmap/costmap_raw", self.on_map, 1)  # 까닭 분석용 기록
        self.create_subscription(Odometry, f"/{NS}/sim/truth", self.on_truth, qos_profile_sensor_data)
        self.create_subscription(RobotState, c.name("robot_state", pode=NS),
                                 lambda m: setattr(self, "state", m), to_ros_qos(c.qos("robot_state")))
        self.move = ActionClient(self, MoveTo, c.name("move_to", pode=NS))
        self.back = ActionClient(self, Retreat, c.name("retreat", pode=NS))
        self.mode = self.create_client(SetMode, c.name("robot_set_mode", robot=NS))
        self.beat = self.create_publisher(Header, c.name("heartbeat"), to_ros_qos(c.qos("heartbeat")))
        self.create_timer(0.2, lambda: self.beat.publish(Header(frame_id="fleet_manager")))

    def on_truth(self, m):
        p = m.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.truth = (t, pose)
        self.rows.append((t, time.monotonic(), *pose, gap(pose, self.box) if self.box else ""))

    def on_map(self, m):
        d, o = m.metadata, m.metadata.origin.position
        self.maps.append({"t": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "frame": m.header.frame_id,
                          "res": d.resolution, "w": d.size_x, "h": d.size_y, "ox": o.x, "oy": o.y,
                          "truth": self.truth[1] if self.truth else None,
                          "lethal": [i for i, v in enumerate(m.data) if v == 254]})

    def wait(self, cond, limit):
        end = time.monotonic() + limit
        while time.monotonic() < end:
            if cond():
                return True
            time.sleep(0.01)
        return False

    def live(self):
        got = {}
        for name, want in WANT.items():
            client = self.create_client(GetParameters, f"/{NS}/{name}/get_parameters")
            assert client.wait_for_service(60.0), name
            for _ in range(30):  # 막 뜬 노드는 아직 선언하지 않은 값이 있다
                fut = client.call_async(GetParameters.Request(names=list(want)))
                assert self.wait(fut.done, 20.0), name
                if len(fut.result().values) == len(want):
                    break
                time.sleep(1.0)
            for key, v in zip(want, fut.result().values, strict=True):
                got[f"{name} {key}"] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value,
                                        4: v.string_value}.get(v.type)
        return got, all(got[f"{n} {k}"] == v for n, w in WANT.items() for k, v in w.items())

    def go(self, client, goal):
        fut = client.send_goal_async(goal)
        assert self.wait(fut.done, 10.0) and fut.result().accepted, "goal not accepted"
        return fut.result(), fut.result().get_result_async()

    def line(self, target, to):
        """관제처럼 지금 추정 자세에서 목표까지 곧은 선."""
        at = self.state.pose
        goal = MoveTo.Goal(target_id=target, final_goal=True, mode="follow_path",
                           target_pose=Pose2D(x=to[0], y=to[1], theta=math.atan2(to[1] - at.y, to[0] - at.x)))
        for x, y in ((at.x, at.y), to):
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            goal.path.append(p)
        return goal

    def drop(self, x, y):
        self.box = (x, y)  # 놓기 전에 적는다: 상자가 나타난 때부터 응답을 받기까지의 간격도 잰다
        out = subprocess.run(spawn_argv(WORLD, "box", Obstacle(0.0, ("a", "b"), 0.5, 1.0, x, y, 0.0), SIZE),
                             capture_output=True, text=True).stdout
        return reply_ok(out)


def run(n, rec):
    assert n.wait(lambda: n.truth and n.state, 120.0), "no robot"
    assert n.move.wait_for_server(120.0) and n.back.wait_for_server(10.0) and n.mode.wait_for_service(10.0)
    rec["live"], rec["live_ok"] = n.live()
    fut = n.mode.call_async(SetMode.Request(request_id=str(uuid.uuid4()), mode="NORMAL"))
    assert n.wait(fut.done, 10.0) and fut.result().accepted, "mode"
    time.sleep(3.0)
    for to in START:
        for _ in range(3):  # Nav2가 막 켜졌으면 거절할 수 있다
            _, res = n.go(n.move, n.line("SETUP", to))
            assert n.wait(res.done, 60.0), "setup timeout"
            got = res.result().result
            if got.success:
                break
            time.sleep(3.0)
        assert got.success, f"setup failed: {got.reason}"
    time.sleep(3.0)
    x0, y0, yaw0 = n.truth[1]
    rec["start"] = [round(v, 4) for v in n.truth[1]]
    rec["placed"] = True
    if SCENE == "back_box":
        rec["placed"] = n.drop(x0 - REAR + BACK_GAP + SIZE[0] / 2, y0)  # 서쪽을 본다: 뒤는 동쪽
        time.sleep(3.0)
    first = len(n.rows)
    t0, w0 = n.truth[0], time.monotonic()
    if SCENE.startswith("back"):
        handle, res = n.go(n.back, Retreat.Goal(distance_m=BACK_M[SCENE], speed_mps=0.05))
        if SCENE == "back_drop":  # 물러나는 도중에 놓는다. 자리는 다와 같다(처음 몸 뒤 0.10 m)
            assert n.wait(lambda: n.truth[1][0] - x0 >= DROP_AFTER, 20.0), (
                f"did not start: {res.result().result.reason if res.done() else 'still running'}")
            rec["placed"] = n.drop(x0 - REAR + BACK_GAP + SIZE[0] / 2, y0)
            rec["gap_when_placed_m"] = round(gap(n.truth[1], n.box), 3)
            # 이미 끝났거나 늦게 놓였으면 "물러나는 도중에 6 ~ 7 cm 뒤에 나타난 상자"가 아니다
            rec["placed"] = rec["placed"] and not res.done() and 0.05 <= rec["gap_when_placed_m"] <= 0.075
    else:
        at = n.state.pose
        handle, res = n.go(n.move, n.line("CONTROL" if SCENE == "control" else "AGENT", (at.x - 0.5, at.y)))
        if SCENE != "clear":
            assert n.wait(lambda: x0 - n.truth[1][0] >= DROP_AFTER, 20.0), (
                f"did not start: {res.result().result.reason if res.done() else 'still running'}")
            asked = n.truth[1][0]
            rec["placed"] = n.drop(x0 - DROP_AHEAD - SIZE[0] / 2, y0)
            rec["box_ahead_m"] = [round(x - (x0 - DROP_AHEAD), 3) for x in (asked, n.truth[1][0])]
    touched = lambda: SCENE == "control" and n.rows[-1][5] == 0.0  # noqa: E731
    n.wait(lambda: res.done() or touched(), 60.0)
    if not res.done():
        rec["touched_first"] = touched()
        handle.cancel_goal_async()
        n.wait(res.done, 10.0)
    rec["result"] = [res.result().result.success, res.result().result.reason] if res.done() else None
    rec["took_s"] = round(n.truth[0] - t0, 2)
    time.sleep(5.0)
    end = time.monotonic()
    rec["rtf"] = round((n.truth[0] - t0) / (end - w0), 3)
    rows = n.rows[first:]
    gaps = [r[5] for r in rows if r[5] != ""]
    gone = [math.hypot(r[2] - x0, r[3] - y0) for r in rows]
    rec.update(min_gap_m=round(min(gaps), 4) if gaps else None, end_gap_m=round(gaps[-1], 4) if gaps else None,
               moved_m=round(gone[-1], 4), came_back_m=round(max(gone) - gone[-1], 4),
               end_yaw_off_deg=round(math.degrees(math.remainder(rows[-1][4] - yaw0, 2 * math.pi)), 1),
               state=n.state.state)
    # 사이는 시뮬 시각, 처음과 끝은 벽시계로 본다(상자를 놓는 동안 시뮬이 잠깐 서므로)
    inside = [b[0] - a[0] for a, b in zip(rows, rows[1:], strict=False)]
    rec["row_gap_s"] = round(max([*inside, rows[0][1] - w0, end - rows[-1][1]]), 3)
    valid = rec["live_ok"] and rec["placed"] and rec["rtf"] >= RTF_MIN and rec["row_gap_s"] <= ROW_GAP_S
    ok, why = rec["result"] or (None, "no result")
    rec["pass"] = {
        "drop": lambda: rec["min_gap_m"] > 0 and why == "NAV_ABORTED" and rec["came_back_m"] <= 0.01,
        "clear": lambda: ok is True, "back_clear": lambda: ok is True,
        "back_far": lambda: ok is True and rec["moved_m"] > BACK_GAP,
        "back_box": lambda: rec["min_gap_m"] > 0 and ok is False,
        "back_drop": lambda: rec["min_gap_m"] > 0 and ok is False and why == "OBSTACLE_BEHIND",
        "control": lambda: rec["min_gap_m"] == 0.0}[SCENE]()
    rec["verdict"] = "INVALID" if not valid else "PASS" if rec["pass"] else "FAIL"


def main():
    rclpy.init()
    node = Scene()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    rec = {"scene": SCENE, "verdict": "INVALID"}
    try:
        run(node, rec)
    except Exception as e:  # noqa: BLE001 - 어떤 까닭이든 무효로 적는다
        rec["error"] = repr(e)
    with open(OUT / "truth.csv", "w", newline="") as f:
        csv.writer(f).writerows([("sim_s", "wall_s", "x", "y", "yaw", "gap_m"), *node.rows])
    (OUT / "local_costmap.json").write_text(json.dumps(node.maps))
    (OUT / "judge.json").write_text(json.dumps(rec, indent=1, ensure_ascii=False))
    print({k: v for k, v in rec.items() if k != "live"}, flush=True)
    os._exit(0)


main()
