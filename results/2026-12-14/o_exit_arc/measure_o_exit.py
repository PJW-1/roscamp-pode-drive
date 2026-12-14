"""12-14 O 출발(out_out) 다리의 실제 몸~벽 틈을 bag에서 잰다.

자세 둘: state(지도 자세, AMCL + odom tf)와 odom만(다리 시작의 지도-odom 회전으로 맞춤).
몸은 Nav2 발자국 다각형, 벽은 서쪽 x = 0(단차 면) · 북쪽 y = 0.98.
쓰기: python3 measure_o_exit.py <bag 폴더 상위(A3D/robot)> <관제 기록 폴더>
"""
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
    """O 둘레 8 cm 안에서 마지막으로 1 s 넘게 서 있던 순간(5 mm 안에 머묾)부터 O_OUT 근처(y < 0.665, x < 0.30)까지.
    O를 떠나 8 cm 원을 벗어나는 때마다 한 구간이다. 60 s 안에 O_OUT 근처에 닿지 않으면 빠진다(main이 도킹 수와 맞춘다)."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{robot_dir}/{tag}_{rob}', storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/state']))
    out, anchor, still, start = [], None, None, None
    while r.has_next():
        _, data, t = r.read_next()
        ts = t / 1e9
        m = deserialize_message(data, get_message(types[f'/{rob}/state']))
        p = (m.pose.x, m.pose.y)
        inside = math.hypot(p[0] - 0.31, p[1] - 0.90) < 0.08
        if not inside:
            anchor = None  # 머문 시간은 O 둘레 안에서만 센다
        elif anchor is not None and math.dist(p, anchor[0]) < 0.005:
            if ts - anchor[1] >= 1.0:
                still = ts
        else:
            anchor = (p, ts)
        if start is None and not inside and still is not None and ts - still < 30:
            start = still
        if start is not None and p[1] < 0.665 and p[0] < 0.30:
            out.append((start, ts))
            start, still = None, None
        elif start is not None and ts - start > 60:
            start, still = None, None
    return out


def o_docks(rec_dir, tag, rob):
    """관제 기록에서 그 로봇의 O(OUTBOUND) 도킹 수. O를 떠나는 수와 견준다."""
    n = 0
    for line in open(f'{rec_dir}/fleet_{tag}.jsonl'):
        if '"DOCKED"' in line and '"at OUTBOUND' in line and f'"robot": "{rob}"' in line:
            n += 1
    return n


def main(robot_dir, rec_dir, runs=RUNS):
    for tag, rob in dict.fromkeys(runs):
        n, m = o_docks(rec_dir, tag, rob), len(departures(robot_dir, tag, rob))
        print(f'{tag} {rob}: O 도킹 {n}번, 잰 출발 {m}번' + ('' if n == m else '  <- 수가 다르다(빠지거나 판이 O에서 끝남)'))
    print('다리 | 출발 지도 자세 | 몸~서쪽 벽 최소 틈(state / odom만) | 그때 중심 x · 방향 | 몸~북쪽 벽 최소 틈 | 다리 시간')
    legs = [(tag, rob, w) for tag, rob in dict.fromkeys(runs) for w in departures(robot_dir, tag, rob)]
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
    # 쓰기: measure_o_exit.py <bag 폴더> <관제 기록 폴더> [TAG:로봇 ...]  (없으면 RUNS)
    extra = [tuple(a.split(':')) for a in sys.argv[3:]]
    main(sys.argv[1], sys.argv[2], extra or RUNS)
