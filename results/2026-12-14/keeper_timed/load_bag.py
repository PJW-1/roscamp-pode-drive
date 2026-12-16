# ---- bag 읽기: plan · plan_kept · 전역 costmap (읽기만) ----
import math
import pickle
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

A3D = "/home/ane/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real"
BAGS = {
    "s2_rs": (f"{A3D}/robot/1214_navfn_a3g_abba_rs", "pode2"),
    "s2b_tb": (f"{A3D}/robot/1214_tb_a3g", "pode2"),
    "s3_pode1": (f"{A3D}/robot/1214_s3_pode1", "pode1"),
    "s3_pode3": (f"{A3D}/robot/1214_s3_pode3", "pode3"),
}


def _stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def load(uri, ns):
    want = {f"/{ns}/plan": "plan", f"/{ns}/plan_kept": "kept",
            f"/{ns}/global_costmap/costmap": "grid"}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(want)))
    out = {"plan": [], "kept": [], "grid": [], "t0": None}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        msg = deserialize_message(raw, get_message(types[topic]))
        t = t_ns * 1e-9
        kind = want[topic]
        if kind == "grid":
            i = msg.info
            q = i.origin.orientation
            out["grid"].append(dict(
                t=t, stamp=_stamp(msg.header), ox=i.origin.position.x, oy=i.origin.position.y,
                yaw=2.0 * math.atan2(q.z, q.w), res=i.resolution, w=i.width, h=i.height,
                data=np.frombuffer(bytes(np.array(msg.data, dtype=np.int8).tobytes()),
                                   dtype=np.int8).copy()))
        else:
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            out[kind].append(dict(t=t, stamp=_stamp(msg.header), pts=pts))
    # bag 시작 시각
    meta = rosbag2_py.Info().read_metadata(uri, "mcap")
    out["t0"] = meta.starting_time.nanoseconds * 1e-9
    return out


if __name__ == "__main__":
    dst = sys.argv[1]
    for key, (uri, ns) in BAGS.items():
        d = load(uri, ns)
        d["ns"] = ns
        with open(f"{dst}/{key}.pkl", "wb") as f:
            pickle.dump(d, f)
        print(key, ns, "plan", len(d["plan"]), "kept", len(d["kept"]), "grid", len(d["grid"]))
