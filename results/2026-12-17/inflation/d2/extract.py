#!/usr/bin/env python3
"""bag에서 분석에 쓸 값만 뽑아 pickle로 남긴다.  쓰기: extract.py <mcap> <출력 pkl>"""
import math
import pickle
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec / 1e9


def main(src, out):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=src, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    d = {k: [] for k in ('odom', 'cmd', 'map_odom', 'scan', 'plan', 'state')}
    while r.has_next():
        name, raw, t = r.read_next()
        t /= 1e9
        k = name.split('/')[-1]
        if k not in ('odom', 'cmd_vel', 'tf', 'scan', 'plan_kept', 'state'):
            continue
        m = deserialize_message(raw, get_message(types[name]))
        if k == 'odom':
            p, v = m.pose.pose, m.twist.twist
            d['odom'].append((stamp(m.header), p.position.x, p.position.y, yaw(p.orientation),
                              v.linear.x, v.angular.z))
        elif k == 'cmd_vel':
            d['cmd'].append((t, m.linear.x, m.angular.z))
        elif k == 'tf':
            for g in m.transforms:
                if g.child_frame_id.endswith('odom'):
                    q = g.transform.translation
                    d['map_odom'].append((t, q.x, q.y, yaw(g.transform.rotation)))
        elif k == 'scan':
            d['scan'].append((t, stamp(m.header), m.angle_min, m.angle_increment,
                              np.array(m.ranges, dtype=np.float32)))
        elif k == 'plan_kept':
            d['plan'].append((t, np.array([(p.pose.position.x, p.pose.position.y,
                                            yaw(p.pose.orientation)) for p in m.poses])))
        else:
            d['state'].append((t, m.state, m.current_goal, m.local_yield))
    for k in ('odom', 'cmd', 'map_odom'):
        d[k] = np.array(d[k])
    with open(out, 'wb') as f:
        pickle.dump(d, f)


main(*sys.argv[1:3])
