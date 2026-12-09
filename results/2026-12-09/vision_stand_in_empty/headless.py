# 비전 대역 헤드리스 판 한 판: 가짜 상자 표시 · 자세(끊는 구간 포함)를 내고 vision/detections를 받아 판정한다.
# 사용: python3 headless.py --out <판 폴더>   (대역 노드는 run.sh가 따로 띄운다)
import argparse
import json
import math
import sys
import time

# ---- 기준(criteria.md와 같다) ----
MAX_GAP_S = 0.3
MIN_HZ = 8.0
POSE_RATIO_MIN = 0.95
SETTLE_S = 0.3  # 자세가 돌아온 뒤 첫 판단까지 여유
STOP_GUARD_S = 0.15  # 자세가 끊긴 뒤 이미 받은 자세로 한 번 더 낼 수 있는 여유
POSE_HZ = 30.0
# (시작 s, 끝 s, 자세 냄)
PHASES = ((0.0, 3.0, False), (3.0, 8.0, True), (8.0, 11.0, False), (11.0, 16.0, True))
TOPIC = "/pode1/vision/detections"


def pose_on(t: float) -> bool:
    return any(a <= t < b and on for a, b, on in PHASES)


def judge(recs: list) -> dict:
    """recs = [(판 시작 뒤 받은 s, 개수, 종류들, frame, stamp 0 아님), ...]. ROS 없이 시험한다."""
    out = {"messages": len(recs)}
    failed = []
    if len(recs) < 2:
        return {**out, "verdict": "FAIL", "failed": ["messages"]}
    ts = [r[0] for r in recs]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    out["max_gap_s"] = round(max(gaps), 3)
    out["hz"] = round((len(ts) - 1) / (ts[-1] - ts[0]), 2)
    # 판 끝까지 이어졌는지: 마지막 받은 뒤 판 끝까지도 간격으로 본다
    out["tail_s"] = round(PHASES[-1][1] - ts[-1], 3)
    no_pose, with_pose, bad_header = [], [], 0
    for t, n, kinds, frame, stamped in recs:
        if frame != "base_footprint" or not stamped:
            bad_header += 1
        on = [(a, b) for a, b, p in PHASES if p and a <= t < b]
        last_on_end = max((b for a, b, p in PHASES if p and b <= t), default=-math.inf)
        if on and t - on[0][0] >= SETTLE_S:
            with_pose.append(n == 1 and kinds == ["object"])
        elif not on and t - last_on_end >= STOP_GUARD_S:
            no_pose.append(n == 0)
    out["empty_in_no_pose"] = sum(no_pose)
    out["nonempty_in_no_pose"] = len(no_pose) - sum(no_pose)
    out["pose_object_ratio"] = round(sum(with_pose) / len(with_pose), 3) if with_pose else 0.0
    out["bad_header"] = bad_header
    if out["max_gap_s"] > MAX_GAP_S or out["tail_s"] > MAX_GAP_S:
        failed.append("max_gap_s")
    if out["hz"] < MIN_HZ:
        failed.append("hz")
    if out["nonempty_in_no_pose"] or not no_pose:
        failed.append("no_pose_empty")
    if out["pose_object_ratio"] < POSE_RATIO_MIN:
        failed.append("pose_object_ratio")
    if bad_header:
        failed.append("bad_header")
    return {**out, "verdict": "FAIL" if failed else "PASS", "failed": failed}


def run(out_dir: str) -> int:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from vision_msgs.msg import Detection3DArray
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init()
    node = rclpy.create_node("b2_headless")
    marker_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    markers = node.create_publisher(MarkerArray, "/sim/obstacle_markers", marker_qos)
    truth = node.create_publisher(Odometry, "/pode1/sim/truth", 10)
    recs, t0 = [], [None]

    def on_det(msg):
        if t0[0] is None:
            return
        st = msg.header.stamp
        recs.append((time.monotonic() - t0[0], len(msg.detections),
                     [d.results[0].hypothesis.class_id for d in msg.detections],
                     msg.header.frame_id, bool(st.sec or st.nanosec)))

    node.create_subscription(Detection3DArray, TOPIC, on_det, 10)
    # 대역이 뜰 때까지 기다린다
    end = time.monotonic() + 20.0
    while time.monotonic() < end and node.count_publishers(TOPIC) == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers(TOPIC) != 1:
        print(f"stand-in publishers {node.count_publishers(TOPIC)}, want 1", file=sys.stderr)
        return 5
    box = Marker()
    box.header.frame_id = "map"
    box.ns, box.id, box.type, box.action = "obstacles", 0, Marker.CUBE, Marker.ADD
    box.pose.position.x, box.pose.position.y, box.pose.position.z = 0.9, 0.5, 0.06
    box.pose.orientation.w = 1.0
    box.scale.x = box.scale.y = box.scale.z = 0.12
    markers.publish(MarkerArray(markers=[box]))
    # 판 시작: 첫 받은 메시지 전부터 시각을 잰다
    t0[0] = time.monotonic()
    next_pose = 0.0
    while True:
        t = time.monotonic() - t0[0]
        if t >= PHASES[-1][1]:
            break
        if t >= next_pose:
            if pose_on(t):
                odom = Odometry()
                odom.header.frame_id = "map"
                odom.header.stamp = node.get_clock().now().to_msg()
                odom.pose.pose.position.x, odom.pose.pose.position.y = 0.4, 0.5
                odom.pose.pose.orientation.w = 1.0
                truth.publish(odom)
            next_pose += 1.0 / POSE_HZ
        rclpy.spin_once(node, timeout_sec=0.005)
    verdict = judge(recs)
    with open(f"{out_dir}/recs.json", "w") as f:
        json.dump(recs, f)
    with open(f"{out_dir}/verdict.json", "w") as f:
        json.dump(verdict, f, indent=1)
    items = " ".join(f"{k}={v}" for k, v in verdict.items() if k not in ("verdict", "failed"))
    print(f"VERDICT {verdict['verdict']} {items}"
          + (f" failed={','.join(verdict['failed'])}" if verdict["failed"] else ""))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if verdict["verdict"] == "PASS" else 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    sys.exit(run(ap.parse_args().out))
