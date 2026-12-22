"""WSL 쪽 Nav2 확인: 임시 경기장 지도를 쓰거나(--write-map), robot_bridge.py 위에 뜬 Nav2에 목표 하나를 보낸다.

    python3 nav_check.py --write-map <폴더>
    python3 nav_check.py --out <폴더> --ns pode1 --goal 1.20,0.35,0     (nav_check.sh가 환경을 넣고 부른다)

기준은 README.md "Nav2 확인의 판정 기준"과 같다. 결과: <out>/nav.json (판정, Nav2 결과, 참 자세로 잰 목표까지 거리, AMCL 자세 오차, 걸린 시간), <out>/nav_truth.csv.
"""

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import bridge_math as bm

CELL, MARGIN = 0.01, 0.15  # m, 배치 지도(arena_v7_a1)와 같은 칸과 여백
GOAL_ERROR, AMCL_ERROR = 0.080, 0.030  # m, 판정 기준


def write_map(folder: Path) -> None:
    """임시 경기장(bridge_math의 벽과 상자)의 map_server 지도. 벽 밖은 모름(회색)이다."""
    nx, ny = (round((size + 2 * MARGIN) / CELL) for size in (bm.ARENA_X, bm.ARENA_Y))

    def value(x, y):
        out = max(-x, x - bm.ARENA_X, -y, y - bm.ARENA_Y)  # 벽 안쪽 면에서 밖으로 나간 거리
        if out > 0:
            return 0 if out < bm.WALL_T else 205
        inside = any(abs(x - cx) < sx / 2 and abs(y - cy) < sy / 2 for cx, cy, sx, sy, _ in bm.BOXES)
        return 0 if inside else 254

    rows = [bytes(value((i + 0.5) * CELL - MARGIN, (j + 0.5) * CELL - MARGIN) for i in range(nx)) for j in range(ny)]
    (folder / "map.pgm").write_bytes(b"P5\n%d %d\n255\n" % (nx, ny) + b"".join(reversed(rows)))
    (folder / "map.yaml").write_text(
        f"image: map.pgm\nmode: trinary\nresolution: {CELL}\norigin: [{-MARGIN}, {-MARGIN}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


def drive(a) -> dict:
    import rclpy
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    x, y, yaw = (float(v) for v in a.goal.split(","))
    cli = ["--ros-args", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"]
    rclpy.init(args=cli)
    node = Node("isaac_nav_check", namespace=a.ns, parameter_overrides=[Parameter("use_sim_time", value=True)])
    truth = []

    def on_truth(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        truth.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, bm.yaw_of(q.w, q.x, q.y, q.z)))

    node.create_subscription(Odometry, "sim/truth", on_truth, 50)
    buffer = Buffer()
    listener = TransformListener(buffer, node)  # noqa: F841 (살아 있어야 tf를 받는다)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def spin_until(done, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not done():
            rclpy.spin_once(node, timeout_sec=0.1)
        return done()

    if not spin_until(lambda: truth, a.wait):
        return dict(result="no sim/truth")
    if not spin_until(lambda: client.server_is_ready() and buffer.can_transform("map", "base_footprint", Time()), a.wait):
        return dict(result="Nav2 not ready", action_server=client.server_is_ready(), frames=buffer.all_frames_as_string())
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    handle, end = None, time.monotonic() + a.wait
    while handle is None and time.monotonic() < end:  # bt_navigator가 켜지기 전에는 거절한다
        sent = client.send_goal_async(goal)
        if spin_until(sent.done, 10) and sent.result().accepted:
            handle = sent.result()
        else:
            spin_until(lambda: False, 2)
    if handle is None:
        return dict(result="goal not accepted")
    t0, start, wall = truth[-1][0], truth[-1][1:], time.monotonic()
    answer = handle.get_result_async()
    if not spin_until(answer.done, a.limit):
        spin_until(handle.cancel_goal_async().done, 5)
    took, end_pose = truth[-1][0] - t0, truth[-1][1:]
    status = {getattr(GoalStatus, k): k for k in dir(GoalStatus) if k.startswith("STATUS_")}
    out = dict(result=status[answer.result().status] if answer.done() else "timeout", goal=(x, y, yaw), start=start,
               end=end_pose, sim_s=took, wall_s=time.monotonic() - wall,
               goal_error_m=math.hypot(end_pose[0] - x, end_pose[1] - y),
               goal_error_yaw_deg=math.degrees(bm.wrap(end_pose[2] - yaw)))
    if answer.done():
        out["error_code"], out["error_msg"] = answer.result().result.error_code, answer.result().result.error_msg
    try:
        tr = buffer.lookup_transform("map", "base_footprint", Time()).transform
        out["amcl_error_m"] = math.hypot(tr.translation.x - end_pose[0], tr.translation.y - end_pose[1])
    except TransformException as e:
        out["tf_error"] = repr(e)
    with (a.out / "nav_truth.csv").open("w", newline="") as f:
        csv.writer(f).writerows([("t", "x", "y", "yaw"), *([round(v, 5) for v in row] for row in truth)])
    return out


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--write-map", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--ns", default="pode1")
    p.add_argument("--goal", default="1.20,0.35,0", help="x,y,yaw (m, rad)")
    p.add_argument("--wait", type=float, default=240.0, help="Nav2가 뜨기를 기다리는 시간(s)")
    p.add_argument("--limit", type=float, default=60.0, help="주행 시간 상한(s)")
    a = p.parse_args()
    if a.write_map:
        write_map(a.write_map)
        return 0
    (a.out / "nav.json").unlink(missing_ok=True)  # 앞 판 결과가 남지 않게
    result = drive(a)
    result["checks"] = {"result": result["result"] == "STATUS_SUCCEEDED",
                        "goal": result.get("goal_error_m", math.inf) <= GOAL_ERROR,
                        "amcl": result.get("amcl_error_m", math.inf) <= AMCL_ERROR}
    result["verdict"] = "PASS" if all(result["checks"].values()) else "FAIL"
    (a.out / "nav.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
