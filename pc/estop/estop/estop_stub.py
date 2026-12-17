"""estop 대역: estop 노드가 없는 실행에서 /safety/estop에 active=false를 한 번 내고 그대로 둔다 (ES-03 · F-42 (다)).

estop 노드와 한 실행에 함께 띄우지 않는다(그건 launch가 지킨다). 이 파일의 발행자 확인은 안전망일 뿐 보증이 아니다:
디스커버리 서버 환경은 discover_wait_s보다 발견이 늦을 수 있다.
"""
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from fleet_core.common.contract import load_contract, to_ros_qos
from fleet_interfaces.msg import EStop
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class EStopStub(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__("estop_stub", parameter_overrides=parameter_overrides)
        self.done = False
        self.refused = False
        wait_s = self.declare_parameter("discover_wait_s", 2.0).value
        self._contract = load_contract(
            get_package_share_directory("fleet_interfaces") + "/contract.yaml")
        self._pub = None
        self._timer = self.create_timer(wait_s, self._on_wait_over)
        self.get_logger().info("estop_stub: active=false 대역(estop 노드가 없는 실행 전용)")

    def _on_wait_over(self):
        self._timer.cancel()                # 한 번만
        topic = self._contract.name("estop")
        if self.count_publishers(topic) > 0:
            # 발행기는 만들지 않는다(진짜 정지를 덮지 않음)
            self.refused = True
            self.get_logger().error(
                f"{topic}에 이미 발행자가 있어 대역을 내지 않는다(estop 노드와 함께 띄우지 않는다)")
        else:
            # 발행기는 guard를 통과한 뒤에 만든다(자기 발행기가 count_publishers에 섞이지 않게)
            self._pub = self.create_publisher(
                EStop, topic, to_ros_qos(self._contract.qos("estop")))
            now = time.time_ns()
            msg = EStop()
            msg.active = False
            msg.source = "ADMIN"
            msg.stamp = Time(sec=now // 10**9, nanosec=now % 10**9)
            self._pub.publish(msg)
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = EStopStub()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.refused:
            code = 1
        else:
            rclpy.spin(node)                # 발행기(LATCHED)를 살려 둔다
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
