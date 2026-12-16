"""실패 순간마다 뒤로 물러날 수 있는 거리(scan)와 금지 구역을 벗어나는 데 드는 거리를 잰다.

사용: python3 rear_room.py <bag 폴더> <replay_events.csv> <나올 csv>
몸 모양은 nav2_params.yaml 전역 · 지역 코스트맵의 다각형, 금지 구역은 지도 1 cm판의 작업대 도크 칸이다.
"""
import bisect
import csv
import math
import sys
from collections import Counter

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

BODY = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
        (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
        (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
KEEPOUT = (1.72, 0.33, 9.9, 0.43)  # x0 y0 x1 y1


def inside(p, poly):
    hit = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
            hit = not hit
    return hit


def main(bag, events, out):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    scan_topic = next(n for n, t in types.items() if t == "sensor_msgs/msg/LaserScan")
    static_topic = next(n for n in types if n.endswith("/tf_static"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[scan_topic, static_topic]))
    print("scan", scan_topic)
    links, times, scans = {}, [], []
    while r.has_next():
        topic, raw, t = r.read_next()
        if topic == static_topic:
            for tr in deserialize_message(raw, TFMessage).transforms:
                links[tr.child_frame_id] = (tr.header.frame_id, tr.transform)
        else:
            times.append(t / 1e9)
            scans.append(raw)
    frame = deserialize_message(scans[0], LaserScan).header.frame_id
    x = y = yaw = 0.0
    name = frame
    while name in links and name != "base_footprint":
        name, tr = links[name]
        a = math.atan2(2 * (tr.rotation.w * tr.rotation.z + tr.rotation.x * tr.rotation.y),
                       1 - 2 * (tr.rotation.y ** 2 + tr.rotation.z ** 2))
        x, y = (tr.translation.x + x * math.cos(a) - y * math.sin(a),
                tr.translation.y + x * math.sin(a) + y * math.cos(a))
        yaw += a
    if name != "base_footprint":
        raise SystemExit(f"no static transform from {frame} to base_footprint: stopped at {name}")
    print("lidar", frame, "->", name, round(x, 4), round(y, 4), round(math.degrees(yaw), 1))
    rows = []
    for e in csv.DictReader(open(events)):
        if e["kind"] != "fail":
            continue
        t = float(e["t"])
        i = bisect.bisect_left(times, t)
        i = min((j for j in (i - 1, i) if 0 <= j < len(times)), key=lambda j: abs(times[j] - t))
        s = deserialize_message(scans[i], LaserScan)
        pts = []
        for k, d in enumerate(s.ranges):
            if s.range_min < d < min(s.range_max, 1.0):
                a = yaw + s.angle_min + k * s.angle_increment
                p = (x + d * math.cos(a), y + d * math.sin(a))
                if not inside(p, BODY):
                    pts.append(p)
        room = next((d / 100 for d in range(1, 31)
                     if any(inside((p[0] + d / 100, p[1]), BODY) for p in pts)), 0.31)
        px, py, h = float(e["x"]), float(e["y"]), math.radians(float(e["yaw_deg"]))
        x0, y0, x1, y1 = KEEPOUT
        need = next(d / 100 for d in range(0, 40)
                    if not (x0 <= px - d / 100 * math.cos(h) <= x1
                            and y0 <= py - d / 100 * math.sin(h) <= y1))
        rows.append({"t": e["t"], "x": e["x"], "y": e["y"], "yaw_deg": e["yaw_deg"],
                     "plan": e["plan_base"], "cell": e["cell_base"],
                     "scan_dt_s": f"{times[i] - t:.2f}",
                     "rear_free_m": f"{room - 0.01:.2f}", "leave_keepout_m": f"{need:.2f}"})
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    own = [r for r in rows if int(r["cell"]) >= 99]
    print("own-cell failures", len(own))
    print("rear_free_m", sorted(Counter(r["rear_free_m"] for r in own).items()))
    print("leave_keepout_m", sorted(Counter(r["leave_keepout_m"] for r in own).items()))
    print("free >= 0.10:", sum(float(r["rear_free_m"]) >= 0.10 for r in own),
          " free >= needed:", sum(float(r["rear_free_m"]) >= float(r["leave_keepout_m"]) for r in own))


main(*sys.argv[1:4])
