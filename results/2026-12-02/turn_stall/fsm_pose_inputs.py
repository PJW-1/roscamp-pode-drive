#!/usr/bin/env python3
"""재생 입력의 둘째 판: pode_fsm이 발행한 RobotState 자세(5 Hz)를 pose로 바꾼 사본을 만든다.

extract_replay_inputs.py의 pose는 bag TF를 다시 합친 것이라 로봇이 본 자세와 mm 단위로 다를 수 있다.
사용: python3 fsm_pose_inputs.py <입력 폴더> <출력 폴더> [zst를 풀 임시 폴더]
"""
import gzip
import json
import subprocess
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def open_bag(src: Path, tmp: Path):
    files = sorted(src.glob("*.mcap"))
    if not files:
        zst = sorted(src.glob("*.mcap.zst"))
        if not zst:
            return None
        out = tmp / zst[0].name[:-4]
        if not out.exists():
            subprocess.run(["zstd", "-q", "-d", "-o", str(out), str(zst[0])], check=True)
        files = [out]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(files[0]), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    return r


def main() -> int:
    src_dir, out_dir = Path(sys.argv[1]), Path(sys.argv[2])
    tmp = Path(sys.argv[3]) if len(sys.argv) > 3 else out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    cache: dict[str, list] = {}
    for f in sorted(src_dir.glob("*.json.gz")):
        d = json.load(gzip.open(f))
        if not d["pose"] or not any(leg["mode"] == "nav_goal" for leg in d["legs"]):
            continue
        if d["source"] not in cache:
            r = open_bag(Path(d["source"]), tmp)
            rows = []
            if r is not None:
                types = {t.name: t.type for t in r.get_all_topics_and_types()}
                r.set_filter(rosbag2_py.StorageFilter(
                    topics=[t for t in types if t.endswith("/state")]))
                while r.has_next():
                    topic, raw, _ = r.read_next()
                    m = deserialize_message(raw, get_message(types[topic]))
                    rows.append([m.stamp.sec + m.stamp.nanosec * 1e-9, m.pose.x, m.pose.y, m.pose.theta])
            cache[d["source"]] = sorted(rows)
        t0, t1 = d["pose"][0][0], d["pose"][-1][0]
        d["pose"] = [p for p in cache[d["source"]] if t0 <= p[0] <= t1]
        d["notes"] = (d.get("notes") or "") + " | pose = RobotState 자세(5 Hz)"
        with gzip.open(out_dir / f.name, "wt") as w:
            json.dump(d, w)
        print(f.name, len(d["pose"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
