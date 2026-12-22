"""로봇 명령 · 참 자세 · /clock을 누가 내는지 0.2 s마다 적는다. fleet.launch.py가 띄운다.

    python3 topic_watch.py <로봇 이름> <쓸 파일>     줄: {"t": 시뮬 시각, "topics": {주제: [노드 이름, ...]}}
"""

import json
import sys

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter


def main():
    robot, path = sys.argv[1:3]
    rclpy.init()
    node = Node("topic_watch", parameter_overrides=[Parameter("use_sim_time", value=True)])

    def names(topic):
        return sorted(f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_publishers_info_by_topic(topic))

    with open(path, "w", buffering=1, encoding="utf-8") as f:
        def write():
            topics = {t: names(t) for t in (f"/{robot}/cmd_vel", f"/{robot}/sim/truth", "/clock")}
            f.write(json.dumps({"t": node.get_clock().now().nanoseconds * 1e-9, "topics": topics}) + "\n")

        node.create_timer(0.2, write, clock=Clock(clock_type=ClockType.STEADY_TIME))
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass


if __name__ == "__main__":
    main()
