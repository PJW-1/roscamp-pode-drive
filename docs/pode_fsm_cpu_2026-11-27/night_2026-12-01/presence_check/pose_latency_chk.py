#!/usr/bin/env python3
"""확인용: MOVING 메시지마다 지연과 자세 유무를 적는다(저장소 pose_latency.py의 변형, 커밋하지 않음)."""
import argparse, statistics, time
import rclpy
from fleet_interfaces.msg import RobotState
from pode_fsm.contract import default_contract_path, load_contract, to_ros_qos

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="pode2"); ap.add_argument("--secs", type=float, default=30.0)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    rclpy.init(); node = rclpy.create_node("pose_latency_chk")
    c = load_contract(default_contract_path())
    with_pose, no_pose = [], []
    def on_state(msg):
        now_ns = time.time_ns()
        if msg.state != RobotState.STATE_MOVING:
            return
        lat = (now_ns - (msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec)) / 1e6
        p = msg.pose
        (no_pose if (p.x == 0.0 and p.y == 0.0 and p.theta == 0.0) else with_pose).append(lat)
    node.create_subscription(RobotState, c.name("robot_state", pode=a.ns), on_state, to_ros_qos(c.qos("robot_state")))
    end = time.monotonic() + a.secs
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node(); rclpy.try_shutdown()
    allv = sorted(with_pose + no_pose)
    wp = sorted(with_pose)
    print(f"{a.label}: CHK moving={len(allv)} no_pose={len(no_pose)} "
          f"under5ms={sum(1 for v in allv if v < 5.0)} min={allv[0] if allv else float('nan'):.2f} "
          f"mean_all={statistics.fmean(allv) if allv else float('nan'):.2f} "
          f"mean_with_pose={statistics.fmean(wp) if wp else float('nan'):.2f} max={allv[-1] if allv else float('nan'):.2f}")
    print(f"{a.label}: RAW " + " ".join(f"{v:.1f}" for v in allv))

if __name__ == "__main__":
    main()
