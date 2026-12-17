#!/usr/bin/env python3
"""검출 노드에 넣을 입력: bag의 scan을 지금 시각으로 다시 내고, 만든 영상을 로봇 송출과 같은 형식(H.264 RTP)으로 보낸다.

    ROS_DOMAIN_ID=71 python3 feed.py <영상.mp4> <초> pode1=<bag 폴더> [pode2=...]
"""

import subprocess
import sys
import time

import rclpy
import rosbag2_py
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

PORTS = {"pode1": 4000, "pode2": 4001, "pode3": 4002}


def scans(folder, topic, limit_s):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=folder, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    first, out = None, []
    while reader.has_next():
        _, data, at = reader.read_next()
        first = at if first is None else first
        if (at - first) / 1e9 > limit_s:
            break
        out.append(((at - first) / 1e9, deserialize_message(data, LaserScan)))
    return out


def main():
    video, limit_s = sys.argv[1], float(sys.argv[2])
    bags = dict(a.split("=", 1) for a in sys.argv[3:])
    rclpy.init()
    node = rclpy.create_node("feed")
    queue = []
    for ns, folder in bags.items():
        pub = node.create_publisher(LaserScan, f"/{ns}/scan", qos_profile_sensor_data)
        queue += [(t, ns, pub, m) for t, m in scans(folder, f"/{ns}/scan", limit_s)]
    queue.sort(key=lambda q: q[0])
    send = [subprocess.Popen(
        ["gst-launch-1.0", "-q", "filesrc", f"location={video}", "!", "qtdemux", "!", "h264parse", "!",
         "rtph264pay", "config-interval=1", "pt=96", "!", "udpsink", "host=127.0.0.1", f"port={PORTS[ns]}"])
        for ns in bags]
    print("feeding", {ns: sum(q[1] == ns for q in queue) for ns in bags}, flush=True)
    start = time.monotonic()
    try:
        for t, _, pub, m in queue:
            time.sleep(max(0.0, start + t - time.monotonic()))
            m.header.stamp = node.get_clock().now().to_msg()
            pub.publish(m)
    finally:
        for p in send:
            p.terminate()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
