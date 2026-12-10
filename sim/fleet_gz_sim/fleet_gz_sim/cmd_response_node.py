"""/<ns>/cmd_vel을 지연 + 1차 응답으로 거른 값을 /<ns>/cmd_vel_gz에 낸다(시뮬 전용).
브리지가 cmd_vel_gz를 Gazebo로 넘긴다. spec은 cmd_response.parse_spec 형식, 주기는 sim 시각 기준 rate_hz.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter

from fleet_gz_sim.cmd_response import CmdResponse, parse_spec


class CmdResponseNode(Node):
    def __init__(self):
        super().__init__("cmd_response",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        ns = self.declare_parameter("robot", "pode1").value
        spec = parse_spec(self.declare_parameter("spec", "").value)
        rate = float(self.declare_parameter("rate_hz", 100.0).value)
        self._logic = CmdResponse(spec)
        self._pub = self.create_publisher(Twist, f"/{ns}/cmd_vel_gz", 10)
        self.create_subscription(Twist, f"/{ns}/cmd_vel", self._on_cmd, 10)
        self.create_timer(1.0 / rate, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist) -> None:
        self._logic.push(self._now(), msg.linear.x, msg.angular.z)

    def _tick(self) -> None:
        out = Twist()
        out.linear.x, out.angular.z = self._logic.step(self._now())
        self._pub.publish(out)


def main():
    rclpy.init()
    node = CmdResponseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
