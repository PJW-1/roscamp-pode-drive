#!/usr/bin/env python3
"""판 전 확인: 로봇 카메라 앞에 세운 인간 모형이 vision/boxes에 person으로 나오는지 센다.

    python3 person_seen.py pode1 --seconds 15      # 한 번이라도 나오면 0, 안 나오면 1, 검출이 안 오면 2
"""
import argparse
import collections
import sys
import time

import rclpy
from vision_msgs.msg import Detection2DArray


def summary(name, frames):
    """frames: 영상마다 상자 [(종류, 점수), ...]. 돌려주는 것은 (끝값, 한 줄 글)."""
    if not frames:
        return 2, f"{name} 검출 안 옴(영상 또는 검출 노드 확인)"
    kinds, best = collections.Counter(), 0.0
    for boxes in frames:
        kinds.update({k for k, _ in boxes})
        best = max([best] + [s for k, s in boxes if k == "person"])
    n, others = kinds.pop("person", 0), ", ".join(f"{k} {v}" for k, v in kinds.most_common()) or "없음"
    return (0 if n else 1), (f"{name} person {'보임' if n else '안 보임'}: 영상 {len(frames)}장 가운데 {n}장"
                             f"({100 * n / len(frames):.0f} %), 가장 높은 점수 {best:.2f}, 다른 종류(장): {others}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("robot")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--wait", type=float, default=40.0, help="첫 검출을 기다리는 시간(모델 올리기)")
    a = ap.parse_args()
    rclpy.init()
    node, frames = rclpy.create_node("person_seen"), []
    node.create_subscription(Detection2DArray, f"/{a.robot}/vision/boxes", lambda m: frames.append(
        [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score) for d in m.detections if d.results]), 5)
    start = time.monotonic()
    while not frames and time.monotonic() - start < a.wait:
        rclpy.spin_once(node, timeout_sec=0.2)
    frames.clear()
    start = time.monotonic()
    while time.monotonic() - start < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.2)
    rc, text = summary(a.robot, frames)
    print(text)
    return rc


if __name__ == "__main__":
    sys.exit(main())
