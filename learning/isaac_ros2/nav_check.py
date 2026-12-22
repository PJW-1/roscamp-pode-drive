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
# ---- 판정 기준 (README.md "Nav2 확인의 판정 기준") ----
TIME_LIMIT = 60.0  # s, 시뮬 시각과 실제 시각 모두
GOAL_ERROR, AMCL_ERROR = 0.080, 0.030  # m
FRESH = 0.5  # s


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


def checks(r: dict) -> dict[str, bool]:
    """drive()의 값마다 합격인지. 값이 없으면 불합격이다."""
    def within(name, limit):
        return abs(r.get(name, math.inf)) <= limit

    return {
        "result": r["result"] == "STATUS_SUCCEEDED",
        "time": within("sim_s", TIME_LIMIT) and within("wall_s", TIME_LIMIT),
        "goal": within("goal_error_m", GOAL_ERROR),
        "amcl": within("amcl_error_m", AMCL_ERROR),
        "truth is fresh": within("truth_age_s", FRESH) and within("truth_silent_s", FRESH),
        "tf is fresh": within("tf_age_s", FRESH),
        "one bridge": r.get("publishers") == {"/clock": 1, "sim/truth": 1},
    }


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
    truth, heard = [], [0.0]  # 참 자세, 마지막으로 받은 실제 시각

    def on_truth(m):
        heard[0] = time.monotonic()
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
    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    t0, start, wall = now(), truth[-1][1:], time.monotonic()
    answer = handle.get_result_async()
    if not spin_until(answer.done, TIME_LIMIT):
        spin_until(handle.cancel_goal_async().done, 5)
    t1, end_pose = now(), truth[-1][1:]
    status = {getattr(GoalStatus, k): k for k in dir(GoalStatus) if k.startswith("STATUS_")}
    out = dict(result=status[answer.result().status] if answer.done() else "timeout", goal=(x, y, yaw), start=start,
               end=end_pose, sim_s=t1 - t0, wall_s=time.monotonic() - wall,
               truth_age_s=t1 - truth[-1][0], truth_silent_s=time.monotonic() - heard[0],
               publishers={n: len(node.get_publishers_info_by_topic(node.resolve_topic_name(n)))
                           for n in ("/clock", "sim/truth")},
               goal_error_m=math.hypot(end_pose[0] - x, end_pose[1] - y),
               goal_error_yaw_deg=math.degrees(bm.wrap(end_pose[2] - yaw)))
    if answer.done():
        out["error_code"], out["error_msg"] = answer.result().result.error_code, answer.result().result.error_msg
    try:
        found = buffer.lookup_transform("map", "base_footprint", Time())
        tr, out["tf_age_s"] = found.transform, t1 - Time.from_msg(found.header.stamp).nanoseconds * 1e-9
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
    a = p.parse_args()
    if a.write_map:
        write_map(a.write_map)
        return 0
    (a.out / "nav.json").unlink(missing_ok=True)  # 앞 판 결과가 남지 않게
    result = drive(a)
    result["checks"] = checks(result)
    result["verdict"] = "PASS" if all(result["checks"].values()) else "FAIL"
    (a.out / "nav.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(json.dumps(result, indent=1))
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
