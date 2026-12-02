#!/usr/bin/env python3
"""왕복 판의 다리마다 CLI를 띄운 때부터 첫 /plan, 첫 cmd_vel 움직임까지의 시간을 낸다.
  zstd -d robot/pode2/1202_ts_rpp/*.mcap.zst  (처음 한 번)
  source /opt/ros/jazzy/setup.bash && python3 analysis/plan_timing.py > replay/plan_timing.txt
goal을 받은 시각은 로그에 없다(이 키트의 Nav2는 INFO를 찍지 않는다). 첫 /plan이 goal을 받은 뒤 처음 나오는 흔적이다.
"""
import gzip
import json
import time
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RC = Path(__file__).resolve().parent.parent


def hms(t):
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 100) % 100:02d}"


r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=str(RC / "robot/pode2/1202_ts_rpp"), storage_id="mcap"),
       rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
plans, cmd = [], []
while r.has_next():
    topic, data, stamp = r.read_next()
    if topic == "/pode2/plan":
        plans.append(stamp * 1e-9)
    elif topic == "/pode2/cmd_vel":
        m = deserialize_message(data, get_message(types[topic]))
        cmd.append((stamp * 1e-9, m.linear.x, m.angular.z))
d = json.load(gzip.open(RC / "replay/inputs/2026-12-02_1202_ts_rpp_pode2.json.gz"))
for lg in d["legs"]:
    t0 = lg["t_start"]
    p = next(t for t in plans if t >= t0 - 1)
    c = next(t for t, v, w in cmd if t >= t0 and (abs(v) > 0.005 or abs(w) > 0.05))
    print(f"{lg['target_id']}: CLI {hms(t0)}, 첫 /plan +{p - t0:.2f} s, 첫 움직임 +{c - t0:.2f} s, /plan → 움직임 {c - p:.2f} s")
