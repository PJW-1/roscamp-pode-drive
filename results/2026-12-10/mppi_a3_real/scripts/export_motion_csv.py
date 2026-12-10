#!/usr/bin/env python3
"""판 bag에서 감속 분석용 작은 CSV를 뽑는다(bag은 100 MB를 넘어 git에 못 올림).
  source /opt/ros/jazzy/setup.bash
  python3 export_motion_csv.py robot/<TAG> motion/<TAG>
나오는 파일: cmd_vel.csv(t, vx, wz) · odom.csv(t, x, y, yaw, vx, wz) · amcl.csv(t, x, y, yaw)
  scan_min.csv(t, 앞 ±45° · 왼쪽 45~135° · 오른쪽 -135~-45° · 전체 최솟값 m) · selector.csv(t, controller)
구역 각도는 base_link 기준(라이다 장착 yaw를 tf_static에서 읽어 더함). 시각은 bag 수신 시각(로봇 시계, 초)."""
import csv
import math
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def static_yaws(bag):
    # tf_static의 child -> (parent, yaw). 라이다가 base_link에 180° 돌려 달려 있어 각도를 바로잡는다
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    names = [t.name for t in r.get_all_topics_and_types() if t.name.endswith("/tf_static")]
    r.set_filter(rosbag2_py.StorageFilter(topics=names))
    tree = {}
    while r.has_next():
        _, data, _ = r.read_next()
        for t in deserialize_message(data, TFMessage).transforms:
            tree[t.child_frame_id] = (t.header.frame_id, yaw(t.transform.rotation))
    return tree


def frame_yaw(tree, frame):
    total = 0.0
    while frame in tree and frame != "base_link":
        frame, y = tree[frame]
        total += y
    if frame != "base_link":
        raise SystemExit(f"tf_static에서 {frame}부터 base_link까지 이어지지 않는다")
    return total


def sector_min(msg, lo, hi, off):
    best = math.inf
    for i, r in enumerate(msg.ranges):
        a = math.atan2(math.sin(msg.angle_min + i * msg.angle_increment + off),
                       math.cos(msg.angle_min + i * msg.angle_increment + off))
        if lo <= a <= hi and msg.range_min <= r <= msg.range_max:
            best = min(best, r)
    return "" if best == math.inf else f"{best:.3f}"


def main(bag, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = {"cmd_vel": "cmd_vel", "odom": "odom", "amcl_pose": "amcl", "scan": "scan_min",
            "controller_selector": "selector"}
    files, writers = {}, {}
    heads = {"cmd_vel": ["t", "vx", "wz"], "odom": ["t", "x", "y", "yaw", "vx", "wz"],
             "amcl": ["t", "x", "y", "yaw"], "scan_min": ["t", "front", "left", "right", "all"],
             "selector": ["t", "controller"]}
    for name, head in heads.items():
        files[name] = open(out / f"{name}.csv", "w", newline="", encoding="utf-8")
        writers[name] = csv.writer(files[name])
        writers[name].writerow(head)
    cls = {}
    tree = static_yaws(bag)
    off = None
    while r.has_next():
        topic, data, ns = r.read_next()
        key = next((v for k, v in want.items() if topic.endswith("/" + k)), None)
        if key is None:
            continue
        cls.setdefault(topic, get_message(types[topic]))
        m = deserialize_message(data, cls[topic])
        t = f"{ns / 1e9:.3f}"
        w = writers[key]
        if key == "cmd_vel":
            tw = getattr(m, "twist", m)
            w.writerow([t, f"{tw.linear.x:.4f}", f"{tw.angular.z:.4f}"])
        elif key == "odom":
            p = m.pose.pose
            w.writerow([t, f"{p.position.x:.4f}", f"{p.position.y:.4f}", f"{yaw(p.orientation):.4f}",
                        f"{m.twist.twist.linear.x:.4f}", f"{m.twist.twist.angular.z:.4f}"])
        elif key == "amcl":
            p = m.pose.pose
            w.writerow([t, f"{p.position.x:.4f}", f"{p.position.y:.4f}", f"{yaw(p.orientation):.4f}"])
        elif key == "scan_min":
            if off is None:
                off = frame_yaw(tree, m.header.frame_id.split("/")[-1])
                print(f"라이다 frame {m.header.frame_id}: base_link 기준 {math.degrees(off):.1f}°")
            w.writerow([t, sector_min(m, -math.pi / 4, math.pi / 4, off),
                        sector_min(m, math.pi / 4, 3 * math.pi / 4, off),
                        sector_min(m, -3 * math.pi / 4, -math.pi / 4, off), sector_min(m, -math.pi, math.pi, off)])
        else:
            w.writerow([t, m.data])
    for f in files.values():
        f.close()


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
