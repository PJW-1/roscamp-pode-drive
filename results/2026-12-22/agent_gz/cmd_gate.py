#!/usr/bin/env python3
"""바퀴 막기 대역(F7 앞 로봇 멈춤). run.sh가 launch보다 먼저 띄운다(launch는 cmd_gate:=true, sim.patch).
/<로봇>/cmd_vel을 그대로 /<로봇>/cmd_vel_gated(브리지가 Gazebo로 넘김)로 옮기고, /agent_gz/freeze(std_msgs/String, 로봇 이름
또는 빈 글)가 가리키는 로봇은 명령을 버리고 20 Hz로 0을 낸다. 로봇 쪽 pode_fsm · Nav2는 그대로 돌고 상태도 그대로 보고한다.
  cmd_gate.py pode1 pode2 pode3"""
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class Gate(Node):
    def __init__(self, robots):
        super().__init__("agent_gz_cmd_gate")
        self.frozen = ""
        self.pubs = {r: self.create_publisher(Twist, f"/{r}/cmd_vel_gated", 10) for r in robots}
        for r in robots:
            self.create_subscription(Twist, f"/{r}/cmd_vel", lambda m, r=r: self._cmd(r, m), 10)
        self.create_subscription(String, "/agent_gz/freeze", self._freeze, 10)
        self.create_timer(0.05, self._hold)

    def _cmd(self, r, m):
        if r != self.frozen:
            self.pubs[r].publish(m)

    def _freeze(self, m):
        if m.data != self.frozen and (m.data in self.pubs or m.data == ""):
            self.get_logger().info(f"freeze {m.data or '(none)'}")
            self.frozen = m.data

    def _hold(self):
        if self.frozen:
            self.pubs[self.frozen].publish(Twist())


def main():
    rclpy.init()
    node = Gate(sys.argv[1:] or ["pode1", "pode2", "pode3"])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
