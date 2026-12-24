#!/usr/bin/env python3
"""사람 모형 확인: 로봇 앞에 세운 모형의 검출이 끊기지 않는지 잰다. 로봇은 서 있고, 스택과 카메라가 켜져 있어야 한다.

    python3 person_seen.py pode1 --seconds 15      # 첫 줄이 합격 · 미달. 합격 0, 미달 1, 검출이 안 옴 2

회피 규칙이 읽는 vision/detections로 본다(카메라의 person 상자가 라이다 자리와 짝지어진 것).
"""
import argparse
import math
import sys
import time

GAP_S, LOST_PCT, SCORE = 1.0, 5.0, 0.5  # 끊김 한도: pode_fsm이 검출을 낡았다고 보는 시간. LOST는 카메라 · 라이다 끊김 묶음
NAMED = ("person", "object", "robot")
LOST = ("camera_lost", "scan_lost")


def verdict(name, frames, boxes, seconds):
    """frames: [(받은 시각, [(종류, 점수, 거리)])], boxes: [사람 상자가 있었나]. (끝값, 글 여러 줄)."""
    if len(frames) < 2:
        return 2, f"미달 {name}: 검출이 오지 않음(카메라 송출 · 검출 노드를 본다)"
    t0 = frames[0][0]
    ok = [(t, [d for k, s, d in items if k == "person" and s >= SCORE]) for t, items in frames]
    seen = [(t, min(d)) for t, d in ok if d]
    marks = [t0, *(t for t, _ in seen), max(frames[-1][0], t0 + seconds)]
    gap = max(b - a for a, b in zip(marks, marks[1:]))
    lost = 100 * sum(any(k in LOST for k, _, _ in items) for _, items in frames) / len(frames)
    named = [k for _, items in frames for k, s, _ in items if k in NAMED and s >= SCORE]
    others = {k: named.count(k) for k in NAMED[1:] if k in named}
    good = bool(seen) and gap <= GAP_S and lost <= LOST_PCT
    dist = f"{sorted(d for _, d in seen)[len(seen) // 2]:.2f} m" if seen else "-"
    return (0 if good else 1), "\n".join([
        f"{'합격' if good else '미달'} {name}: 가장 긴 끊김 {gap:.1f} s(한도 {GAP_S:.1f}), 끊김 알림 {lost:.0f} %(한도 {LOST_PCT:.0f})",
        f"사람 검출 {len(seen)}/{len(frames)}묶음({100 * len(seen) / len(frames):.0f} %), 사람까지 {dist}, 다른 이름 {others or '없음'}",
        f"YOLO 사람 상자 {sum(boxes)}/{len(boxes)}장" if boxes else "YOLO 상자 안 옴",
    ])


def main():
    import rclpy
    from vision_msgs.msg import Detection2DArray, Detection3DArray

    ap = argparse.ArgumentParser()
    ap.add_argument("robot")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--wait", type=float, default=40.0, help="첫 검출을 기다리는 시간(모델 올리기)")
    a = ap.parse_args()
    rclpy.init()
    node, frames, boxes, box_n = rclpy.create_node("person_seen"), [], [], [0]

    def on_det(m):
        items = [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
                  math.hypot(d.bbox.center.position.x, d.bbox.center.position.y)) for d in m.detections if d.results]
        frames.append((time.monotonic(), items))

    def on_box(m):
        box_n[0] += 1
        boxes.append(any(d.results and d.results[0].hypothesis.class_id == "person" for d in m.detections))

    node.create_subscription(Detection3DArray, f"/{a.robot}/vision/detections", on_det, 5)
    node.create_subscription(Detection2DArray, f"/{a.robot}/vision/boxes", on_box, 5)
    start = time.monotonic()
    while not box_n[0] and time.monotonic() - start < a.wait:  # YOLO가 첫 답을 낼 때까지
        rclpy.spin_once(node, timeout_sec=0.2)
    frames.clear(), boxes.clear()
    print(f"재는 중 {a.seconds:.0f} s: 모형을 움직이지 않는다", file=sys.stderr)
    start = time.monotonic()
    while time.monotonic() - start < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.2)
    rc, text = verdict(a.robot, frames, boxes, a.seconds)
    print(text)
    return rc


if __name__ == "__main__":
    sys.exit(main())
