#!/usr/bin/env python3
"""Gazebo 판용 사람 대역: nav_bench의 사람 원기둥을 한 자리에 세우고 /sim/person_markers(CYLINDER)로 알린다.

  person_stand_in.py [--layout d2] [--link X_W X_E] [--fraction 0.5]
기본 자리는 d2_express_box 상자와 같은 곳(급행 X_W→X_E 가운데)이다. Ctrl+C(SIGINT · SIGTERM)면 Gazebo 모델을 치운다.
Gazebo의 bench_<이름> 모델은 ROS 쪽 표시가 없어 비전 대역이 모르므로, 이 스크립트가 같은 모양을 표시로 낸다.
"""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools" / "nav_bench"))
import movers as mv  # noqa: E402

TOPIC = "/sim/person_markers"
GZ_TIMEOUT_MS = 3000


def create_argv(world: str, sdf: str, x: float, y: float) -> list[str]:
    quoted = '"' + sdf.replace("\\", "\\\\").replace('"', '\\"') + '"'
    req = f"sdf: {quoted} pose: {{position: {{x: {x} y: {y} z: 0}}}}"
    return ["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
            "--reptype", "gz.msgs.Boolean", "--timeout", str(GZ_TIMEOUT_MS), "--req", req]


def remove_argv(world: str, name: str) -> list[str]:
    return ["gz", "service", "-s", f"/world/{world}/remove", "--reqtype", "gz.msgs.Entity",
            "--reptype", "gz.msgs.Boolean", "--timeout", str(GZ_TIMEOUT_MS),
            "--req", f'name: "{name}" type: MODEL']


def _interrupt(*_):
    raise KeyboardInterrupt


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--layout", default="d2")
    ap.add_argument("--link", nargs=2, default=["X_W", "X_E"])
    ap.add_argument("--fraction", type=float, default=0.5)
    ap.add_argument("--world", default="arena")
    ap.add_argument("--scenarios", default=str(REPO / "tools" / "nav_bench" / "scenarios.yaml"))
    ap.add_argument("--mover", default="person")
    args = ap.parse_args(argv)
    from fleet_core.traffic.site import load_site
    from fleet_gz_sim.obstacles import edge_point
    mover = mv.load(args.scenarios)["movers"][args.mover]
    if mover.shape != "cylinder":
        raise SystemExit(f"mover {args.mover} is not a cylinder")
    radius, height = mover.size
    x, y, _ = edge_point(load_site(args.layout), tuple(args.link), args.fraction)
    name = f"bench_{mover.name}"
    done = subprocess.run(create_argv(args.world, mv.sdf(mover), x, y), capture_output=True,
                          text=True, timeout=10)
    if done.returncode != 0 or "data: true" not in done.stdout:
        print(f"person_stand_in: Gazebo did not create {name}: {done.stdout}{done.stderr}",
              flush=True)
        return 1
    print(f"person_stand_in: {name} r={radius} h={height} at ({x:.3f}, {y:.3f})", flush=True)

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray
    rclpy.init()
    node = rclpy.create_node("person_stand_in")
    pub = node.create_publisher(MarkerArray, TOPIC, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def send():
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = node.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = "persons", 0, Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, height / 2.0
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2.0 * radius
        m.scale.z = height
        m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.4, 0.1, 1.0
        pub.publish(MarkerArray(markers=[m]))

    send()
    node.create_timer(1.0, send)
    signal.signal(signal.SIGTERM, _interrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        subprocess.run(remove_argv(args.world, name), capture_output=True, timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
