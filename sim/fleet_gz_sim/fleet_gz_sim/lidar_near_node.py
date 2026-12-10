"""lidar_near_filter 노드(시뮬 전용): scan_gz를 받아 근거리 값을 실물처럼 바꿔 scan으로 낸다.
  ros2 run fleet_gz_sim lidar_near_filter --ros-args -r __ns:=/pode1 -p use_sim_time:=true
규칙은 lidar_near.py.
"""
from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from fleet_gz_sim.lidar_near import press

# ---- 이름 ----
SCAN_IN = "scan_gz"
SCAN_OUT = "scan"


class LidarNearFilter(Node):
    def __init__(self):
        super().__init__("lidar_near_filter")
        self._pub = self.create_publisher(LaserScan, SCAN_OUT, qos_profile_sensor_data)
        self.create_subscription(LaserScan, SCAN_IN, self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg: LaserScan) -> None:
        msg.ranges = press(msg.ranges, msg.range_min).tolist()
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = LidarNearFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
