#!/usr/bin/env python3
"""TT-75 끼임 판정 재설계: Gazebo 판 bag에서 판정 재생에 쓰는 값만 뽑아 npz로 남긴다.

뽑는 것(시각은 모두 header 시각 = 시뮬 초):
- scan: 시각, 빔 거리(float32), 각, base_footprint←라이다 변환(tf_static)
- odom: 시각, 자세(x, y, yaw), 속도(v, w)
- 추정 자세: /<ns>/tf의 map→odom(AMCL)을 odom 자세에 붙인 것(scan 시각마다)
- 참 자세 /<ns>/sim/truth
- FollowWall/state 시각(controller 주기)과 벽 판정, static_watch 메시지

쓰기: python3 extract.py <판 폴더> <출력.npz> [--ns pode3]
"""
from __future__ import annotations

import argparse
import math
import sys
from bisect import bisect_right
from pathlib import Path

import numpy as np


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    have = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=have))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in have}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a ⊕ b, 자세는 (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--ns", default="pode3")
    a = ap.parse_args()
    ns = a.ns
    topics = [f"/{ns}/scan", f"/{ns}/odom", f"/{ns}/tf", f"/{ns}/tf_static", f"/{ns}/sim/truth",
              f"/{ns}/FollowWall/state", f"/{ns}/FollowWall/static_watch", f"/{ns}/cmd_vel",
              f"/{ns}/amcl_pose", "/central/events"]
    bag = read_bag(a.run / "bag", topics)

    # base_footprint ← 라이다
    scans = bag[f"/{ns}/scan"]
    if not scans:
        sys.exit("no scan")
    laser_frame = scans[0][1].header.frame_id
    static = {}
    for _, m in bag[f"/{ns}/tf_static"]:
        for tr in m.transforms:
            static[tr.child_frame_id] = (tr.header.frame_id, (tr.transform.translation.x,
                                         tr.transform.translation.y, yaw_of(tr.transform.rotation)))
    lb = (0.0, 0.0, 0.0)
    f = laser_frame
    while f in static and f not in ("base_footprint",):
        parent, tf = static[f]
        lb = compose(tf, lb)
        f = parent
    if f != "base_footprint":
        # base_link 위에 있으면 base_footprint←base_link도 따라간다(없으면 그대로)
        print(f"warning: laser chain ends at {f}", file=sys.stderr)

    # map→odom(AMCL)
    m2o_t, m2o = [], []
    for _, m in bag[f"/{ns}/tf"]:
        for tr in m.transforms:
            if tr.child_frame_id.endswith("odom") and tr.header.frame_id.endswith("map"):
                m2o_t.append(stamp(tr.header.stamp))
                m2o.append((tr.transform.translation.x, tr.transform.translation.y,
                            yaw_of(tr.transform.rotation)))
    order = np.argsort(m2o_t)
    m2o_t = [m2o_t[i] for i in order]
    m2o = [m2o[i] for i in order]

    odom = np.array([(stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                      yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x,
                      m.twist.twist.angular.z) for _, m in bag[f"/{ns}/odom"]])
    odom = odom[np.argsort(odom[:, 0], kind="stable")]

    def odom_at(t):
        i = int(np.searchsorted(odom[:, 0], t))
        i = min(max(i, 1), len(odom) - 1)
        t0, t1 = odom[i - 1, 0], odom[i, 0]
        u = 0.0 if t1 <= t0 else min(1.0, max(0.0, (t - t0) / (t1 - t0)))
        x = odom[i - 1, 1] + u * (odom[i, 1] - odom[i - 1, 1])
        y = odom[i - 1, 2] + u * (odom[i, 2] - odom[i - 1, 2])
        dyaw = math.atan2(math.sin(odom[i, 3] - odom[i - 1, 3]), math.cos(odom[i, 3] - odom[i - 1, 3]))
        return (x, y, odom[i - 1, 3] + u * dyaw)

    def est_at(t):
        k = bisect_right(m2o_t, t) - 1
        if k < 0:
            return (math.nan, math.nan, math.nan)
        return compose(m2o[k], odom_at(t))

    st = np.array([stamp(m.header.stamp) for _, m in scans])
    ranges = np.array([np.asarray(m.ranges, dtype=np.float32) for _, m in scans], dtype=np.float32)
    s0 = scans[0][1]
    est = np.array([est_at(t) for t in st])
    odo = np.array([odom_at(t) for t in st])
    truth = np.array([(stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                       yaw_of(m.pose.pose.orientation)) for _, m in bag[f"/{ns}/sim/truth"]])
    cyc = np.array([(stamp(m.header.stamp), m.wall_seen, m.side, m.measured_dist, m.expected_dist,
                     m.applied_shift) for _, m in bag[f"/{ns}/FollowWall/state"]])
    watch = np.array([(stamp(m.header.stamp), m.obstacle, m.suspect, m.no_progress, m.odom_travel,
                       m.odom_turn, m.scan_change) for _, m in bag[f"/{ns}/FollowWall/static_watch"]])
    cmd = np.array([(t, m.linear.x, m.angular.z) for t, m in bag[f"/{ns}/cmd_vel"]])
    events = [(stamp(m.stamp), m.code, m.source, m.detail) for _, m in bag["/central/events"]]
    # bag 시각 → 시뮬 시각(참 자세 표본으로)
    pairs = np.array([(t, stamp(m.header.stamp)) for t, m in bag[f"/{ns}/sim/truth"]])
    np.savez_compressed(
        a.out, scan_t=st, ranges=ranges, angle_min=s0.angle_min, angle_inc=s0.angle_increment,
        range_min=s0.range_min, range_max=s0.range_max, laser_base=np.array(lb), est=est, odo=odo,
        odom=odom, truth=truth, cycles=cyc if len(cyc) else np.zeros((0, 6)),
        watch=watch if len(watch) else np.zeros((0, 7)), cmd=cmd if len(cmd) else np.zeros((0, 3)),
        bag_sim=pairs, events=np.array(events, dtype=object))
    print(f"{a.run.name}: scans {len(st)} beams {ranges.shape[1]} odom {len(odom)} truth {len(truth)}"
          f" cycles {len(cyc)} watch {len(watch)} m2o {len(m2o_t)} laser {laser_frame} lb {lb}")


if __name__ == "__main__":
    main()
