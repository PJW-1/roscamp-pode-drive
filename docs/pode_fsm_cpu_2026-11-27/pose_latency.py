#!/usr/bin/env python3
"""pode_fsm 상태 발행(/<ns>/state)이 담은 자세가 얼마나 늦게 닿는지 잰다.

자세의 시각은 RobotState.stamp다. pode_fsm은 _publish_state()에서 _pose()가
lookup_transform(map, base_footprint, 최신)으로 얻은 변환 시각을 stamp에 넣는다.
재현기(replay_inputs.py)는 tf를 낼 때 그 시각을 지금으로 찍으므로,
지연 = 이 노드가 메시지를 받은 시스템 시각 − stamp 다(같은 PC라 시계가 같다).
STATE가 MOVING인 메시지만 센다(자세 없는 발행은 stamp가 발행 시각이라 뺀다).
사용: pose_latency.py --ns pode2 --secs 30  → 끝에 한 줄 요약을 찍는다.
"""
import argparse
import statistics
import time

import rclpy
from fleet_interfaces.msg import RobotState
from pode_fsm.contract import default_contract_path, load_contract, to_ros_qos


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="pode2")
    ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--label", default="")
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("pose_latency")
    c = load_contract(default_contract_path())
    lat_ms, other = [], 0

    def on_state(msg):
        nonlocal other
        now_ns = time.time_ns()
        if msg.state != RobotState.STATE_MOVING:
            other += 1
            return
        stamp_ns = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        lat_ms.append((now_ns - stamp_ns) / 1e6)

    node.create_subscription(RobotState, c.name("robot_state", pode=args.ns), on_state,
                             to_ros_qos(c.qos("robot_state")))
    end = time.monotonic() + args.secs
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    if lat_ms:
        q = sorted(lat_ms)
        p95 = q[min(len(q) - 1, int(0.95 * len(q)))]
        print(f"{args.label}: pose latency n={len(q)} mean={statistics.fmean(q):.2f} ms "
              f"median={statistics.median(q):.2f} p95={p95:.2f} max={q[-1]:.2f} other={other}")
    else:
        print(f"{args.label}: pose latency n=0 other={other}")


if __name__ == "__main__":
    main()
