"""bag의 참 자세로 W 둘레(x > 1.70, y < 0.60)에 들 때마다 로봇 발자국과 동쪽 벽(x 1.98) 사이 최소 틈을 잰다.
발자국은 test_layout_v7.FOOTPRINT(로봇 중심 기준, 앞 +x). 방문 하나 = 그 구역에 머문 연속 구간."""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FOOTPRINT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
             (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042),
             (-0.049, -0.049), (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031),
             (0.040, -0.021)]
WALL = 1.98
BAG, ROBOTS = sys.argv[1], sys.argv[2].split(",")
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=BAG, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
rd.set_filter(rosbag2_py.StorageFilter(topics=[f"/{r}/sim/truth" for r in ROBOTS]))
visit = {r: None for r in ROBOTS}
t0 = None
out = []
while rd.has_next():
    name, data, ts = rd.read_next()
    t0 = ts / 1e9 if t0 is None else t0
    t = ts / 1e9 - t0
    r = name.split("/")[1]
    p = deserialize_message(data, get_message(types[name])).pose.pose
    q = p.orientation
    th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    x, y = p.position.x, p.position.y
    inside = x > 1.70 and y < 0.60
    v = visit[r]
    if inside:
        c, s = math.cos(th), math.sin(th)
        gap = WALL - max(x + c * u - s * w for u, w in FOOTPRINT)
        if v is None:
            v = visit[r] = {"t_in": t, "gap": gap, "at": (t, x, y, math.degrees(th)), "xmax": x}
        if gap < v["gap"]:
            v["gap"], v["at"] = gap, (t, x, y, math.degrees(th))
        v["xmax"] = max(v["xmax"], x)
        v["t_out"] = t
    elif v is not None:
        out.append((r, v))
        visit[r] = None
for r, v in visit.items():
    if v is not None:
        out.append((r, v))
for r, v in sorted(out, key=lambda a: a[1]["t_in"]):
    t, x, y, h = v["at"]
    print(f"{r} in {v['t_in']:6.1f}-{v['t_out']:6.1f} s: min east gap {v['gap']*100:5.1f} cm at t {t:6.1f} "
          f"({x:.3f}, {y:.3f}, {h:5.1f} deg), max x {v['xmax']:.3f}")
