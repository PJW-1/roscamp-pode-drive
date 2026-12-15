#!/usr/bin/env python3
"""로봇 bag의 /<ns>/tf · tf_static에 든 (부모 → 자식) 프레임과 초당 횟수를 센다(jsp 끔 · 켬 비교).
    python3 tf_frames.py <bag 폴더> [--ns pode3]
.mcap.zst만 있으면 임시 폴더에 풀어서 읽는다.
"""
import argparse
import shutil
import subprocess
import tempfile
from collections import Counter
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage


def open_dir(path: Path) -> Path:
    if list(path.glob("*.mcap")):
        return path
    tmp = Path(tempfile.mkdtemp(prefix="tf_frames_"))
    for z in path.glob("*.mcap.zst"):
        subprocess.run(["zstd", "-q", "-d", str(z), "-o", str(tmp / z.name[:-4])], check=True)
    shutil.copy(path / "metadata.yaml", tmp)
    return tmp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", type=Path)
    ap.add_argument("--ns", default="pode3")
    a = ap.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(open_dir(a.bag)), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    want = {f"/{a.ns}/tf": "tf", f"/{a.ns}/tf_static": "tf_static"}
    count, t0, t1 = Counter(), None, None
    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic not in want:
            continue
        t0 = t if t0 is None else t0
        t1 = t
        for tr in deserialize_message(data, TFMessage).transforms:
            count[(want[topic], tr.header.frame_id, tr.child_frame_id)] += 1
    span = (t1 - t0) / 1e9 if t0 is not None else 0.0
    print(f"{a.bag.name}: {span:.0f} s")
    for (kind, parent, child), n in sorted(count.items()):
        rate = f"{n / span:.1f}/s" if kind == "tf" and span else f"{n}번"
        print(f"  {kind:9s} {parent} -> {child}: {rate}")


if __name__ == "__main__":
    main()
