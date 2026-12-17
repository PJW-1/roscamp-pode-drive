#!/usr/bin/env python3
"""진짜 모델로 팀 detector.py + fusion.py와 pode_vision의 답을 같은 입력에서 견준다(노드는 띄우지 않는다).

    TEAM_REPO=<팀 클론> ~/vision_venv/bin/python3 compare.py <영상.mp4> <모델.pt> <bag 폴더> <scan 토픽>
"""

import collections
import math
import os
import subprocess
import sys
import types

import cv2
from feed import scans
from pode_vision import matching as M
from pode_vision.yolo import Yolo

REV = "015fd440e"


def team(name):
    text = subprocess.run(["git", "-C", os.environ["TEAM_REPO"], "show", f"{REV}:pode/podeamr/podeamr/{name}.py"],
                          check=True, capture_output=True, text=True).stdout
    module = sys.modules[f"team_{name}"] = types.ModuleType(f"team_{name}")
    exec(compile(text, name, "exec"), module.__dict__)
    return module


def main():
    video, model, bag, topic = sys.argv[1:]
    F, T = team("fusion"), team("detector")
    theirs, ours, p = T.Detector(model), Yolo(model), M.MatchParams()
    lidar = [m for _, m in scans(bag, topic, 1e9)]
    cap, n, boxes, kinds, worst, bad = cv2.VideoCapture(video), 0, 0, collections.Counter(), 0.0, 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        m = lidar[(n * 7) % len(lidar)]
        fields = (list(m.ranges), m.angle_min, m.angle_increment, m.range_min, m.range_max, 10.0)
        width, found = theirs.detect(frame)
        a = F.Fusion().step(1.0, F.Scan(*fields), 1.0, 1.0, F.YoloResult(10.0, F.boxes_from_xyxy(
            [(b.x1, b.y1, b.x2, b.y2) for b in found], [b.confidence for b in found],
            [b.class_name for b in found], width, 62.0))).detections
        seen = M.Boxes(10.0, *ours(frame))
        b = M.detect(1.0, M.Scan(*fields), 1.0, 1.0, seen, p)
        same_boxes = [(x.class_name, x.confidence, x.x1, x.x2) for x in found] == [
            (x.name, x.score, x.x1, x.x2) for x in seen.boxes]
        same = same_boxes and [(d.class_id, d.score) for d in a] == [(d.class_id, d.score) for d in b]
        bad += not same
        worst = max([worst] + [math.hypot(x.x - y.x, x.y - y.y) for x, y in zip(a, b)])
        boxes += len(found)
        kinds.update(d.class_id for d in b)
        n += 1
    print(f"영상 {n}장, 상자 {boxes}개, 검출 {dict(kinds)}, 다른 답 {bad}, 위치 차이 최대 {worst:.1e} m")


if __name__ == "__main__":
    main()
