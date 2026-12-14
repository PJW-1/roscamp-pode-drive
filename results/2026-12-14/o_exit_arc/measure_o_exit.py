"""12-14 O 출발(out_out) 다리의 실제 몸~벽 틈을 bag에서 잰다.

자세 둘: state(지도 자세, AMCL + odom tf)와 odom만(다리 시작의 지도-odom 회전으로 맞춤).
몸은 Nav2 발자국 다각형, 벽은 서쪽 x = 0(단차 면) · 북쪽 y = 0.98.
쓰기: python3 measure_o_exit.py <bag 폴더 상위(A3D/robot)> <관제 기록 폴더>
"""
import json
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FOOT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
        (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
        (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
WEST_X, NORTH_Y = 0.0, 0.98
RUNS = [('1214_s3', 'pode1'), ('1214_s3', 'pode3'), ('1214_s3r', 'pode3')]


def body(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOT]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def departures(robot_dir, tag, rob):
    """state에서 O에 서 있다가(2 s 넘게) 떠나 O_OUT 근처(y < 0.665, x < 0.26)에 닿는 구간들."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{robot_dir}/{tag}_{rob}', storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/state']))
    out, since, last_at, start = [], None, None, None
    while r.has_next():
        _, data, t = r.read_next()
        ts = t / 1e9
        m = deserialize_message(data, get_message(types[f'/{rob}/state']))
        at_o = math.hypot(m.pose.x - 0.31, m.pose.y - 0.90) < 0.08
        if at_o:
            since = since or ts
            last_at = ts
        elif since and last_at - since > 2.0 and start is None:
            start = last_at
        if not at_o and start is None:
            since = None
        if start and m.pose.y < 0.665 and m.pose.x < 0.26:
            out.append((start, ts))
            start, since = None, None
        elif start and ts - start > 15:
            start, since = None, None
    return out


def leg_window(rec, oid, rob):
    t0 = t1 = None
    for line in open(rec):
        e = json.loads(line)
        if e.get('out') == 'MoveOrderCmd' and e.get('order_id') == oid:
            t0 = e['t']
        if t0 and e.get('out') == 'EventOut' and e.get('robot') == rob and e['t'] > t0 \
                and e['code'] == 'SEGMENT_DONE' and 'O_OUT' in e.get('detail', ''):
            t1 = e['t']
            break
    return t0, t1


def main(robot_dir, rec_dir):
    print('다리 | 출발 지도 자세 | 몸~서쪽 벽 최소 틈(state / odom만) | 그때 중심 x · 방향 | 몸~북쪽 벽 최소 틈 | 다리 시간')
    legs = [(tag, rob, w) for tag, rob in RUNS for w in departures(robot_dir, tag, rob)]
    for tag, rob, (t0, t1) in legs:
        oid = f'{rob}@{t0 % 1000:.0f}'
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=f'{robot_dir}/{tag}_{rob}', storage_id='mcap'),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/state', f'/{rob}/odom']))
        st = od = base = start = None
        west = (9, None)
        west_o = 9
        north = 9
        while r.has_next():
            topic, data, t = r.read_next()
            ts = t / 1e9
            if ts < t0 - 2 or ts > t1 + 0.5:
                continue
            m = deserialize_message(data, get_message(types[topic]))
            if topic.endswith('odom'):
                p = m.pose.pose
                od = (p.position.x, p.position.y, yaw(p.orientation))
                continue
            st = (m.pose.x, m.pose.y, m.pose.theta)
            if ts < t0 or od is None:
                continue
            if base is None:
                base, start = (st, od), st
            b = body(*st)
            gx = min(px for px, _ in b) - WEST_X
            if gx < west[0]:
                west = (gx, st)
            north = min(north, NORTH_Y - max(py for _, py in b))
            (s0, o0) = base
            d = s0[2] - o0[2]
            dx, dy = od[0] - o0[0], od[1] - o0[1]
            ox = s0[0] + dx * math.cos(d) - dy * math.sin(d)
            oy = s0[1] + dx * math.sin(d) + dy * math.cos(d)
            west_o = min(west_o, min(px for px, _ in body(ox, oy, od[2] + d)) - WEST_X)
        g, at = west
        print(f'{tag:8s} {oid:9s} | ({start[0]:.3f},{start[1]:.3f},{math.degrees(start[2]):+4.0f}°) | '
              f'{g * 100:5.1f} / {west_o * 100:5.1f} cm | x {at[0]:.3f} · {math.degrees(at[2]):+4.0f}° | '
              f'{north * 100:4.1f} cm | {t1 - t0:4.1f} s')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
