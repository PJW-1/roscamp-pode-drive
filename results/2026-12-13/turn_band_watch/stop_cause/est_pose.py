#!/usr/bin/env python3
"""bag의 /pode1/tf에서 로봇이 믿던 map 자세(map→odom ∘ odom→base_footprint)를 TB 구간 시간만 뽑는다.
controller는 이 자세(odom 틀 + AMCL의 map→odom)로 경로 각을 재므로, 참값(sim/truth)과 다르면 75° 경계 판단이 바뀔 수 있다.
ROS 환경(rosbag2_py)이 필요하다. 시각은 bag 받은 시각(sim)이다(legs JSON과 같은 시계).
  python3 est_pose.py --bag <TB_drop/tb_drop/bag> --legs <TB_drop/legs> --out est_pose.json
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import sys
from pathlib import Path

CTL = "FollowPathMPPI_G_settle_A3_e_f_g_tb"


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a ∘ b, 둘 다 (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def main(argv=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True)
    ap.add_argument("--legs", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    spans = []
    for f in sorted(glob.glob(str(a.legs / f"*_{CTL}_*.json"))):
        r = json.loads(Path(f).read_text(encoding="utf-8"))
        spans.append((r["t_start"], r["t_end"]))
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    rd.set_filter(rosbag2_py.StorageFilter(topics=["/pode1/tf"]))
    map_odom = None
    out = []
    while rd.has_next():
        _, data, t_ns = rd.read_next()
        t = t_ns * 1e-9
        for tr in deserialize_message(data, TFMessage).transforms:
            p = tr.transform.translation
            xf = (p.x, p.y, yaw_of(tr.transform.rotation))
            if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                map_odom = xf
            elif (tr.header.frame_id, tr.child_frame_id) == ("odom", "base_footprint") and map_odom is not None:
                if any(t0 <= t <= t1 for t0, t1 in spans):
                    x, y, yaw = compose(map_odom, xf)
                    out.append([round(t, 4), round(x, 5), round(y, 5), round(yaw, 5)])
    a.out.write_text(json.dumps({"source": "bag /pode1/tf map->odom ∘ odom->base_footprint, 받은 시각",
                                 "poses": out}), encoding="utf-8")
    print(f"{len(out)} poses in {len(spans)} TB legs -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
