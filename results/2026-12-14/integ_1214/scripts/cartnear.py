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
# 카트 (1.413, 0.638)에 가장 가까이 간 로봇 중심과 그 시각(bag 시각)
names = {w: w.split("/")[1] for w in want}
CX, CY = float(sys.argv[2]), float(sys.argv[3])
for w in want:
    rows = tr[w]
    if not rows:
        continue
    m = min(rows, key=lambda r: math.hypot(r[1] - CX, r[2] - CY))
    near = [r for r in rows if math.hypot(r[1] - CX, r[2] - CY) < 0.30]
    print(f"{names[w]} min centre dist {math.hypot(m[1]-CX, m[2]-CY):.3f} m at bag t {m[0]:.1f} ({m[1]:.3f}, {m[2]:.3f}) yaw {m[3]:.2f}; "
          f"within 0.30 m: {near[0][0]:.1f}-{near[-1][0]:.1f} s" if near else f"{names[w]} min {math.hypot(m[1]-CX, m[2]-CY):.3f}")
