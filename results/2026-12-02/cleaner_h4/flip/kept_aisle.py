"""pode1의 Q2 다리에서 bag의 plan_kept(keeper가 낸 길)가 어느 통로로 가는지 차례로 적고, keeper 로그의 바뀜 횟수와 견준다.

쓰는 법: python3 kept_aisle.py <판 폴더 루트> [결과 폴더=이 폴더]   (ROS를 source)
길이 x 0.85~1.35 구간에서 y 평균이 0.40보다 크면 가운데 통로(M), 작으면 남쪽 통로(S)다. 그 구간을 지나지 않으면 '-'.
"""
import json
import sys
from pathlib import Path

import rosbag2_py
from nav_msgs.msg import Path as PathMsg
from rclpy.serialization import deserialize_message

HERE = Path(__file__).resolve().parent
root = Path(sys.argv[1])
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE
logged = {o["run"]: o for o in json.loads((OUT / "keeper_changes.json").read_text(encoding="utf-8"))}
out = []
for name, o in sorted(logged.items(), key=lambda kv: int(kv[0].split("_")[0])):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root / name / "bag"), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/pode1/plan_kept"]))
    t0, t1 = o["order_t"], o["order_t"] + o["arrive_after_s"]
    seq = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        m = deserialize_message(data, PathMsg)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not t0 <= t <= t1:
            continue
        ys = [p.pose.position.y for p in m.poses if 0.85 <= p.pose.position.x <= 1.35]
        aisle = "-" if not ys else ("M" if sum(ys) / len(ys) > 0.40 else "S")
        if aisle != "-" and (not seq or seq[-1][1] != aisle):
            seq.append((round(t - t0, 1), aisle))
    flips = len(seq) - 1 if seq else 0
    log = sum(r["what"] == "changed" for r in o["rows"])
    out.append({"run": name, "aisles": seq, "bag_flips": flips, "logged_changes": log})
    print(name, seq, "bag", flips, "log", log)
(OUT / "kept_aisle.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
