"""비전 연결 헤드리스 한 판: 진짜 pode_fsm 노드(따로 띄운 프로세스) + 가짜 Nav2 + 가짜 검출 + 주문 하나.

  ROS_DOMAIN_ID=<빈 도메인> ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \\
    python3 tools/vision_link/run_scene.py --scene person --link 1 --rep 1 --out <폴더>

주문: 고정 경로 2.0 m → Nav2 목표 2.0 m → 고정 경로 2.0 m. 앞의 두 구간에서 물체를 하나씩 만난다.
결과 한 줄은 <폴더>/<장면>_<on|off>_<회차>.json, pode_fsm 로그는 같은 이름의 .log.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy  # noqa: E402
from fake_world import ROBOT_R, FakeVision, RouteNav, Thing  # noqa: E402
from fleet_interfaces.action import MoveTo  # noqa: E402
from fleet_interfaces.msg import RobotState, Segment  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from probe import Probe  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

A, B, C, D = (0.35, 0.40), (0.35, 2.40), (2.35, 2.40), (2.35, 0.40)
WALLS = [(0.05, 1.0), (0.05, 1.8), (0.35, 2.75), (1.2, 2.75), (2.70, 2.40), (2.65, 1.2)]
SPEED = 0.12
LIMIT_S = 240.0
EAST, NORTH = (1.0, 0.0), (0.0, 1.0)  # 비키는 쪽. 가짜 Nav2는 남쪽으로 돌아가므로 그 반대로 비킨다


# ---- 장면: 회차 1~5마다 선 자리와 비키는 때를 조금씩 바꾼다 ----
def things_of(scene, rep):
    k = (rep - 1) % 5
    p1, p2 = (0.35, 1.43 + 0.052 * k), (1.28 + 0.052 * k, 2.40)
    # 사람 1.0~2.0 s, 로봇 0.5~1.0 s 안에서 고르되, 만들면서 돌려 본 값(0.25 · 0.125 간격)은 피한다
    leave = {"person": 1.08 + 0.21 * k, "robot": 0.53 + 0.107 * k, "cart": 8.0,
             "cut": 6.15 + 0.19 * k, "stays": 10.0}[scene]
    kind = {"robot": "robot", "cart": "object"}.get(scene, "person")
    radius, speed = (ROBOT_R, 0.2) if scene == "robot" else (0.05, 0.4)
    if scene == "cart":
        speed = 5.0  # 치운다
    first = Thing(kind, p1, EAST, radius, leave, speed)
    second = Thing(kind, p2, NORTH, radius, None if scene in ("cart", "stays") else leave, speed)
    return [first, second]


def segment(seq, mode, a, b):
    s = Segment(seq_id=seq, mode=mode, end_node_id=f"N{seq}")
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    poses = []
    for x, y in (a, b):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        poses.append(p)
    if mode == Segment.MODE_NAV_GOAL:
        s.target_pose = poses[1]
    else:
        s.controller_id = "FollowPath"
        s.path.header.frame_id, s.path.poses = "map", poses
    return s


def order():
    return MoveTo.Goal(order_id="o1", base=[
        segment(1, Segment.MODE_FOLLOW_PATH, A, B), segment(2, Segment.MODE_NAV_GOAL, B, C),
        segment(3, Segment.MODE_FOLLOW_PATH, C, D)])


# ---- pode_fsm 로그의 VISION_STOP · VISION_GO 짝 ----
def stands(log):
    out, stop = [], None
    for line in log.splitlines():
        m = re.search(r"VISION_STOP kind=(\w+) at=\(([-\d.]+),([-\d.]+)\)", line)
        if m:
            stop = {"kind": m[1], "at": [float(m[2]), float(m[3])]}
        m = re.search(r"VISION_GO why=(\w+) kind=\w+ after=([\d.]+)s", line)
        if m and stop:
            out.append({**stop, "why": m[1], "after_s": float(m[2])})
            stop = None
    return out + ([{**stop, "why": "open"}] if stop else [])


def run(args):
    name = f"{args.scene}_{'on' if args.link else 'off'}_{args.rep}"
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / f"{name}.log"
    with open(log_path, "w", encoding="utf-8") as log:
        fsm = subprocess.Popen(
            ["ros2", "run", "pode_fsm", "pode_fsm_node", "--ros-args", "-p", "robot_id:=pode1",
             "-p", "loc_trust:=false", "-p", f"vision_link:={'true' if args.link else 'false'}"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            result = drive(args)
        finally:
            os.killpg(fsm.pid, signal.SIGINT)
            try:
                fsm.wait(10.0)
            except subprocess.TimeoutExpired:
                os.killpg(fsm.pid, signal.SIGKILL)
                fsm.wait()
    text = log_path.read_text(encoding="utf-8")
    result.update(name=name, scene=args.scene, link=args.link, rep=args.rep, stands=stands(text),
                  crashed="Traceback" in text.split("KeyboardInterrupt")[0])
    (out / f"{name}.json").write_text(json.dumps(result, ensure_ascii=False) + "\n",
                                      encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))


def drive(args):
    rclpy.init()
    things = things_of(args.scene, args.rep)
    nav = RouteNav(things, start=(*A, math.pi / 2), speed=SPEED)
    vision, probe = FakeVision(nav, WALLS, args.scene == "cut"), Probe("pode1", beat_hz=2.0)
    ex = MultiThreadedExecutor(num_threads=12)
    for n in (nav, vision, probe):
        ex.add_node(n)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    trace = []
    try:
        assert probe.ready(30.0), "no move_to server"
        probe.set_mode()
        end = time.monotonic() + 30.0
        while (s := probe.last_state()) is None or s.state != RobotState.STATE_IDLE:
            assert time.monotonic() < end, "not IDLE"
            time.sleep(0.05)
        time.sleep(1.0)
        t0 = time.monotonic()
        fut = probe.send(order()).get_result_async()
        while not fut.done() and time.monotonic() - t0 < LIMIT_S:
            now = time.monotonic()
            with nav.lock:
                trace.append((round(now - t0, 2), *(round(v, 3) for v in nav.pose),
                              round(nav.v, 3), [[round(c, 3) for c in t.where(now)] for t in things]))
            time.sleep(0.05)
        took = time.monotonic() - t0
        done = fut.result().result if fut.done() else None
        states = [(round(t - t0, 2), m.state, m.obstacle_kind) for t, m in probe.states if t >= t0]
        return {
            "ok": bool(done and done.success), "reason": done.reason if done else "time limit",
            "order_s": round(took, 2), "radius_m": things[0].radius, "min_gap_m": [round(t.min_gap, 3) for t in things],
            "contacts": sum(t.min_gap < 0.0 for t in things),
            "gone_at_s": [round(t.woken + t.leave_s - t0, 2)
                          if t.woken is not None and t.leave_s is not None else None for t in things],
            "still_s": still_spans(trace), "follow_goals": len(nav.goals),
            "nav_goals": len(nav.nav_goals), "backups": len(nav.backups),
            "cancels": len(nav.cancels) + len(nav.nav_goal_cancels),
            "states": changes(states), "detections_sent": vision.sent}
    finally:
        nav.stop()
        ex.shutdown()
        spin.join(5.0)
        for n in (nav, vision, probe):
            n.destroy_node()
        rclpy.shutdown()


def still_spans(trace, least_s=0.3):
    """선 동안: [선 때, 다시 간 때, x, y, 그때 가까운 물체까지 중심 거리]."""
    out, since = [], None
    for t, x, y, _, v, where in trace:
        if v == 0.0:
            since = since or (t, x, y, min(math.dist((x, y), w) for w in where))
        elif since:
            if t - since[0] >= least_s:
                out.append([since[0], t, since[1], since[2], round(since[3], 3)])
            since = None
    return out


def changes(states):
    out = []
    for t, state, kind in states:
        if not out or out[-1][1:] != [state, kind]:
            out.append([t, state, kind])
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--scene", required=True,
                   choices=["person", "robot", "cart", "cut", "stays"])
    p.add_argument("--link", type=int, choices=[0, 1], required=True)
    p.add_argument("--rep", type=int, required=True)
    p.add_argument("--out", required=True)
    run(p.parse_args())
