#!/usr/bin/env python3
"""관제 없이 pode_fsm으로 A ↔ B 왕복을 시킨다(TT-56: pode_fsm이 주행을 맡는 조건).

관제 heartbeat(/fleet/heartbeat, 5 Hz)를 흉내 내고, /<ns>/move_to(MoveTo, mode nav_goal)를 보낸다.
pode_fsm은 MOVING이 되어 Nav2 navigate_to_pose(기본 controller RPP)로 간다.
    fsm_laps.py NS TAG LAPS   (A_X A_Y B_X B_Y START_X START_Y 환경 변수는 laps.sh와 같다)
구간마다 legs_<TAG>.txt에 한 줄. 하나라도 성공이 아니면 멈추고 1로 끝난다.
"""
import math
import os
import sys
import threading
import time

import rclpy
from fleet_interfaces.action import MoveTo
from geometry_msgs.msg import Pose2D
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header

LEG_TIMEOUT_S = 120.0
PAUSE_S = 2.0


def env_xy(kx, ky, dx, dy):
    return float(os.environ.get(kx, dx)), float(os.environ.get(ky, dy))


def main() -> int:
    if len(sys.argv) != 4 or not sys.argv[3].isdigit() or int(sys.argv[3]) < 1:
        print("usage: fsm_laps.py NS TAG LAPS")
        return 2
    ns, tag, laps = sys.argv[1], sys.argv[2], int(sys.argv[3])
    a = env_xy("A_X", "A_Y", 0.18, 0.62)
    b = env_xy("B_X", "B_Y", 0.64, 0.24)
    start = env_xy("START_X", "START_Y", 0.12, 0.10)
    here = os.path.dirname(os.path.abspath(__file__))
    legs = open(os.path.join(here, f"legs_{tag}.txt"), "a")

    def log(line):
        legs.write(line + "\n")
        legs.flush()
        print(line, flush=True)

    rclpy.init()
    node = Node("tt56_fsm_laps")
    hb_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)
    hb = node.create_publisher(Header, "/fleet/heartbeat", hb_qos)
    node.create_timer(0.2, lambda: hb.publish(Header(stamp=node.get_clock().now().to_msg(),
                                                     frame_id="tt56")))
    client = ActionClient(node, MoveTo, f"/{ns}/move_to")
    ex = MultiThreadedExecutor(2)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    rc = 0
    try:
        if not client.wait_for_server(timeout_sec=20.0):
            log(f"{time.strftime('%T')} {tag} move_to server not found")
            return 1
        time.sleep(1.0)  # heartbeat가 먼저 닿게
        log(f"{time.strftime('%F %T')} {ns} {tag} laps={laps} A={a} B={b} via pode_fsm move_to nav_goal")
        prev = start
        plan = []
        for i in range(1, laps + 1):
            plan += [(f"lap{i}", "A", a), (f"lap{i}", "B", b)]
        for lap, name, (x, y) in plan:
            yaw = math.atan2(y - prev[1], x - prev[0])
            goal = MoveTo.Goal(target_id=f"TT56_{name}", target_pose=Pose2D(x=x, y=y, theta=yaw),
                               final_goal=True, mode=MoveTo.Goal.MODE_NAV_GOAL, priority=-1)
            t0 = time.monotonic()
            fut = client.send_goal_async(goal)
            while not fut.done() and time.monotonic() - t0 < 10.0:
                time.sleep(0.05)
            gh = fut.result() if fut.done() else None
            if gh is None or not gh.accepted:
                log(f"{time.strftime('%T')} {tag} {lap} {name} -> ({x}, {y}) REJECTED")
                rc = 1
                break
            res = gh.get_result_async()
            while not res.done() and time.monotonic() - t0 < LEG_TIMEOUT_S:
                time.sleep(0.05)
            dt = time.monotonic() - t0
            if not res.done():
                gh.cancel_goal_async()
                time.sleep(1.0)
                log(f"{time.strftime('%T')} {tag} {lap} {name} -> ({x}, {y}) {dt:.1f} s TIMEOUT")
                rc = 1
                break
            r = res.result().result
            word = "SUCCEEDED" if r.success else f"FAILED {r.reason}"
            log(f"{time.strftime('%T')} {tag} {lap} {name} -> ({x}, {y}) {dt:.1f} s {word}")
            if not r.success:
                rc = 1
                break
            prev = (x, y)
            time.sleep(PAUSE_S)
        else:
            log(f"{time.strftime('%T')} {tag} 끝: {laps}바퀴")
    except KeyboardInterrupt:
        # 끝나면 heartbeat도 멎어 pode_fsm이 1.5 s 뒤 멈춘다(HEARTBEAT_LOST)
        rc = 130
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        legs.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
