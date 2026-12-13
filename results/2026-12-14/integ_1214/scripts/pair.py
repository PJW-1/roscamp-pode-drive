"""bag의 참 자세로 로봇 쌍 사이 중심 거리. 0.17 m(몸 지름 근처) 아래로 내려간 구간마다 최소 거리 · 시각 · 자리.
사용: pair.py <판 폴더>"""
import bisect
import math
import sys
from itertools import combinations
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RUN = Path(sys.argv[1])
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=str(RUN / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
want = [f"/pode{i}/sim/truth" for i in (1, 2, 3)]
rd.set_filter(rosbag2_py.StorageFilter(topics=want))
tr = {w: [] for w in want}
t0 = None
while rd.has_next():
    topic, data, t = rd.read_next()
    t0 = t if t0 is None else t0
    msg = deserialize_message(data, get_message(types[topic]))
    p = getattr(msg, "pose", msg)
    p = getattr(p, "pose", p)
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    tr[topic].append(((t - t0) / 1e9, p.position.x, p.position.y, yaw))
names = {w: w.split("/")[1] for w in want}
LIMIT = 0.17
for a, b in combinations(want, 2):
    A, B = tr[a], tr[b]
    if not A or not B:
        continue
    tb = [r[0] for r in B]
    best, cur = (9.0, None), None
    spans = []
    for ta, xa, ya, wa in A:
        k = bisect.bisect_left(tb, ta)
        if k >= len(B):
            break
        _, xb, yb, wb = B[k]
        d = math.hypot(xa - xb, ya - yb)
        if d < best[0]:
            best = (d, (ta, xa, ya, xb, yb))
        if d < LIMIT:
            if cur is None:
                cur = [ta, ta, d, (ta, xa, ya, math.degrees(wa), xb, yb, math.degrees(wb))]
            cur[1] = ta
            if d < cur[2]:
                cur[2], cur[3] = d, (ta, xa, ya, math.degrees(wa), xb, yb, math.degrees(wb))
        elif cur is not None:
            spans.append(cur)
            cur = None
    if cur is not None:
        spans.append(cur)
    print(f"{names[a]}-{names[b]}: min centre distance {best[0]:.3f} m")
    for s, e, d, (t, xa, ya, wa, xb, yb, wb) in spans:
        print(f"   {s:7.1f}-{e:7.1f} s min {d:.3f} at {t:.1f}: {names[a]} ({xa:.3f}, {ya:.3f}, {wa:5.0f}) {names[b]} ({xb:.3f}, {yb:.3f}, {wb:5.0f})")
