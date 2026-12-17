#!/usr/bin/env python3
"""재생의 지금 값(base) 길이 실물이 그때 낸 /plan과 얼마나 같은지. base2와의 차이(재생 잡음)도 같이 낸다.

사용: repro.py <재생 결과 폴더> <판>=<mcap>:<로봇> ...
"""
import json
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Path
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree


def apart(a, b):
    """a의 점에서 b까지 거리의 최대."""
    return cKDTree(np.asarray(b)).query(np.asarray(a))[0].max()


real, noise = [], []
for item in sys.argv[2:]:
    run, rest = item.split("=")
    bag, robot = rest.rsplit(":", 1)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{robot}/plan"]))
    plans = {}
    while r.has_next():
        _, data, at = r.read_next()
        plans[round(at * 1e-9, 2)] = [(p.pose.position.x, p.pose.position.y)
                                      for p in deserialize_message(data, Path).poses]
    one, two = [], []
    for line in open(f"{sys.argv[1]}/{run}/asks.jsonl"):
        d = json.loads(line)
        if d["status"]["base"] != "ok":
            continue
        if d["kind"] == "plan":
            one.append(apart(d["path"]["base"], plans[d["t"]]))
        if d["status"]["base2"] == "ok":
            two.append(apart(d["path"]["base"], d["path"]["base2"]))
    print(f"{run}: 실물 길과 떨어진 최대 거리 중앙값 {np.median(one) * 100:.1f} cm, 5 cm 넘음 "
          f"{sum(x > .05 for x in one)}/{len(one)} | base2와 중앙값 {np.median(two) * 100:.1f} cm, "
          f"5 cm 넘음 {sum(x > .05 for x in two)}/{len(two)}")
    real += one
    noise += two
print(f"모두: 실물 {np.median(real) * 100:.1f} cm, 5 cm 넘음 {sum(x > .05 for x in real)}/{len(real)} | "
      f"잡음 {np.median(noise) * 100:.1f} cm, 5 cm 넘음 {sum(x > .05 for x in noise)}/{len(noise)}")
