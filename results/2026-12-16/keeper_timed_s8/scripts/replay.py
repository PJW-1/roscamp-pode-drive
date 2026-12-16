# ---- 달림 하나 재생: bag의 tf · scan · state를 1배속으로 내고 1 Hz로 계획을 묻는다 ----
#   replay.py <pode3 bag> <pc bag> <달림> <요청 늦춤 s> <결과 bag 폴더>
import json
import math
import sys
import threading
import time

import rclpy
import rosbag2_py
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message

from count import DRIVES, at

LEAD_S = 20.0
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
COSTMAP = "/pode3/global_costmap/costmap"
RECORD = {"/pode3/plan": Path, "/pode3/plan_kept": Path, COSTMAP: OccupancyGrid}


def read(uri, topics, t0, t1):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    out = []
    while r.has_next():
        topic, raw, n = r.read_next()
        if topic.endswith("tf_static") or t0 <= n / 1e9 <= t1:
            out.append((n / 1e9, topic, raw))
    return out, {t: types[t] for t in topics}


def main():
    robot, pc, drive, phase, outdir = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5]
    _, first, last, goal = next(d for d in DRIVES if d[0] == drive)
    first, last = at(first), at(last)
    t0 = first - LEAD_S
    msgs, types = read(robot, ["/pode3/tf", "/pode3/tf_static", "/pode3/scan"], t0, last + 1.0)
    more, more_types = read(pc, ["/pode2/state"], t0, last + 1.0)
    static = [m for m in msgs if m[1].endswith("tf_static")]
    msgs = sorted((m for m in msgs + more if not m[1].endswith("tf_static")), key=lambda m: m[0])
    types.update(more_types)

    rclpy.init()
    node = rclpy.create_node("replay")
    pubs = {t: node.create_publisher(get_message(k), t, LATCHED if t.endswith("tf_static") else 50)
            for t, k in types.items()}
    clock = node.create_publisher(Clock, "/clock", 10)
    status = node.create_publisher(GoalStatusArray, "/pode3/navigate_to_pose/_action/status", LATCHED)
    client = ActionClient(node, ComputePathToPose, "/pode3/compute_path_keep")
    clear = node.create_client(ClearEntireCostmap, "/pode3/global_costmap/clear_entirely_global_costmap")

    # ---- 나온 길과 costmap을 재생 시각으로 남긴다 ----
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=outdir, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    for i, (t, kind) in enumerate(RECORD.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=t, serialization_format="cdr",
                                                     type="nav_msgs/msg/" + kind.__name__))
    seen = {t: [] for t in RECORD}
    start = [time.monotonic()]

    def now():
        return t0 + time.monotonic() - start[0]

    def keep(topic, msg):
        t = now()
        seen[topic].append(t)
        writer.write(topic, serialize_message(msg), int(t * 1e9))

    for t, kind in RECORD.items():
        node.create_subscription(kind, t, lambda m, t=t: keep(t, m), LATCHED if t == COSTMAP else 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    for _, topic, raw in static:
        pubs[topic].publish(raw)

    # ---- 요청: 실패하면 costmap을 지우고 한 번 더 ----
    asks, done = [], threading.Event()

    def wait(future, limit=5.0):
        end = time.monotonic() + limit
        while not future.done() and time.monotonic() < end:
            time.sleep(0.002)
        return future.result() if future.done() else None

    def ask():
        g = ComputePathToPose.Goal()
        g.goal.header.frame_id = "map"
        g.goal.pose.position.x, g.goal.pose.position.y = goal
        g.goal.pose.orientation.w = 1.0
        g.planner_id = "GridBased"
        handle = wait(client.send_goal_async(g))
        got = wait(handle.get_result_async()) if handle is not None and handle.accepted else None
        return got is not None and got.status == GoalStatus.STATUS_SUCCEEDED

    def asking():
        k = 0
        while (due := first + phase + k) <= last:
            if now() < due:
                time.sleep(0.005)
                continue
            t = now()
            ok, again = ask(), None
            if not ok:
                wait(clear.call_async(ClearEntireCostmap.Request()))
                again = ask()
            asks.append({"t": t, "ok": ok, "again": again, "took": now() - t})
            k = max(k + 1, math.ceil(now() - first - phase))
        done.set()

    def nav(state):
        s = GoalStatus(status=state)
        s.goal_info.goal_id.uuid = [1] * 16
        s.goal_info.stamp.sec = int(first)
        status.publish(GoalStatusArray(status_list=[s]))

    start[0] = time.monotonic()
    print("playing", flush=True)
    i, moving, worst = 0, False, 0.0
    while not done.is_set():
        t = now()
        clock.publish(Clock(clock=rclpy.time.Time(nanoseconds=int(t * 1e9)).to_msg()))
        while i < len(msgs) and msgs[i][0] <= t:
            worst = max(worst, t - msgs[i][0])
            pubs[msgs[i][1]].publish(msgs[i][2])
            i += 1
        if not moving and t >= first:
            if not seen[COSTMAP] or not client.server_is_ready():
                print("not ready: no costmap or no compute_path_keep", flush=True)
                break
            moving = True
            nav(GoalStatus.STATUS_EXECUTING)
            threading.Thread(target=asking, daemon=True).start()
        time.sleep(0.01)
    time.sleep(0.2)
    grids = seen[COSTMAP]
    gaps = sorted(b - a for a, b in zip(grids, grids[1:]))
    with open(outdir + ".json", "w") as f:
        json.dump({"drive": drive, "phase": phase, "valid": moving and bool(asks), "asks": asks,
                   "play_late_max_s": worst, "costmaps": len(grids),
                   "costmap_before_first_s": first - grids[0] if grids else None,
                   "costmap_gap_p50_s": gaps[len(gaps) // 2] if gaps else None}, f, indent=0)
    executor.shutdown()
    spinner.join(timeout=2.0)
    writer.close()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if moving and asks else 1)


main()
