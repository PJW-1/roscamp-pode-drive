#!/usr/bin/env python3
"""카메라 대역: 운반 로봇 둘의 추적(vision/tracks)을 "보이는 사람 없음"으로 10 Hz 낸다. no_people.py <로봇>
시뮬에는 카메라가 없고 사람도 없다. run.sh가 로봇마다 부르지만 DDS 참여자를 늘리지 않게 pode1에서 부른 것 하나가 둘을 맡고 나머지는 바로 끝난다."""
import json
import sys

ROBOTS = ("pode1", "pode2")


def main():
    if sys.argv[1] != ROBOTS[0]:
        return
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("no_people")
    pubs = [node.create_publisher(String, f"/{r}/vision/tracks", QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)) for r in ROBOTS]

    def tell():
        text = json.dumps({"stamp": node.get_clock().now().nanoseconds / 1e9, "frame": "map", "valid": True, "tracks": []})
        for pub in pubs:
            pub.publish(String(data=text))
    node.create_timer(0.1, tell)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
