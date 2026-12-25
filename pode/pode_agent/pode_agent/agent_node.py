"""복구 에이전트 노드: 로봇에서 돌며, 자기 로봇이 막혔을 때 관제가 묻는 것에 도구 하나를 골라 답한다.

- 받음: `agent/down`(관제의 물음 · 도구 답). 냄: `agent/up`(살아 있음 · 도구 호출 · 판단). 이름 공간은 로봇 이름.
- 움직임 명령을 내지 않는다. 도구 호출은 모두 관제로 가고, 관제가 검사해서 받아들인 것만 관제가 실행한다.
- 모델 요청은 관제 PC의 중계(relay_url)로 보낸다. 로봇에는 진짜 키를 두지 않고 표(AGENT_RELAY_TOKEN)만 둔다.
- 중계 주소나 표가 없으면 켜지지 않는다. 가짜 모델은 fake:=true라고 적었을 때만 쓴다(가짜 답도 로봇을 움직인다).
- 이 노드가 죽거나 통신이 끊기면 관제가 묻지 않고 룰 복구로 넘긴다.
"""
from __future__ import annotations

import os

import rclpy
from fleet_core.agent_recovery.remote import HELLO_S, RobotAgent
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

EVENT = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


class AgentNode(Node):
    def __init__(self, **kwargs):
        super().__init__("pode_agent", **kwargs)
        self.fake = self.declare_parameter("fake", False).value
        self.relay_url = self.declare_parameter("relay_url", "").value
        self.model = self.declare_parameter("model", "claude-opus-5-6").value
        self.effort = self.declare_parameter("effort", "low").value
        self.cap = self.declare_parameter("call_cap", 20).value
        robot = self.get_namespace().strip("/")
        if not robot:
            raise ValueError("run this node in the robot's namespace (-r __ns:=/pode1)")
        self._token = os.environ.get("AGENT_RELAY_TOKEN", "")
        if not self.fake and not (self.relay_url and self._token):
            raise ValueError("needs relay_url and AGENT_RELAY_TOKEN (or fake:=true for a wiring test)")
        self._pub = self.create_publisher(String, "agent/up", EVENT)
        self.agent = RobotAgent(robot, self._make_advisor, lambda text: self._pub.publish(String(data=text)))
        self.create_subscription(String, "agent/down", lambda msg: self.agent.on_message(msg.data), EVENT)
        self.create_timer(HELLO_S, self.agent.hello, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.agent.warm()

    def _make_advisor(self, gateway):
        from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, make_anthropic_model
        config = AdvisorConfig(model_id=self.model, effort=self.effort, call_cap=self.cap, fake=self.fake,
                               base_url=self.relay_url)
        model = None if self.fake else make_anthropic_model(config, self._token)
        advisor = Advisor(config, gateway, model=model)
        self.get_logger().info(f"recovery agent ready ({advisor.source})")
        return advisor

    def destroy_node(self) -> None:
        self.agent.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = AgentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
