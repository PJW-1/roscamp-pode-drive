"""기록 재생 에이전트 숫자 따로 확인: 청소 로봇 Nav2 길(/pode3/plan)에 대한 상대의 옆 거리 · 길 따라 거리, 참 중심 거리.
side.py <판 폴더> <상대> <t0> <t1>"""
import math
import sys
from bisect import bisect_right
from pathlib import Path

import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

folder, peer, t0, t1 = Path(sys.argv[1]), sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
me = "pode3"
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
truth = {me: [], peer: []}
plans = []
while reader.has_next():
    topic, raw, ns = reader.read_next()
    if topic in (f"/{me}/sim/truth", f"/{peer}/sim/truth"):
        m = deserialize_message(raw, types[topic])
        s = m.header.stamp
        truth[topic.split("/")[1]].append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y))
    elif topic == f"/{me}/plan":
        m = deserialize_message(raw, types[topic])
        s = m.header.stamp
        plans.append((s.sec + s.nanosec * 1e-9, [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
plans.sort()
pk = [p[0] for p in plans]


def at(rows, t):
    i = max(0, bisect_right([r[0] for r in rows], t) - 1)
    return rows[i][1:]


def project(line, q):
    best, s_acc = None, 0.0
    for (ax, ay), (bx, by) in zip(line, line[1:]):
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        u = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((q[0] - ax) * dx + (q[1] - ay) * dy) / L ** 2))
        px, py = ax + u * dx, ay + u * dy
        d = math.hypot(q[0] - px, q[1] - py)
        if best is None or d < best[1]:
            best = (s_acc + u * L, d)
        s_acc += L
    return best


t = t0
min_side, min_gap = 9.0, 9.0
while t <= t1:
    a, b = at(truth[me], t), at(truth[peer], t)
    gap = math.dist(a, b)
    i = bisect_right(pk, t) - 1
    side = along = float("nan")
    if i >= 0 and len(plans[i][1]) >= 2:
        line = plans[i][1]
        sa, _ = project(line, a)
        sb, off = project(line, b)
        along, side = sb - sa, off
        if 0 < along <= 0.60:
            min_side = min(min_side, side)
    min_gap = min(min_gap, gap)
    print(f"{t:7.2f} gap {gap:.3f} along {along:6.3f} side {side:.3f}")
    t += 0.5
print(f"min gap {min_gap:.3f}  min side while 0<along<=0.60 {min_side:.3f}")
