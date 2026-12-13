"""보기 판 하나: (1) 운반 로봇의 M_E -> Q2 구간 시간 · 속도, (2) 청소 로봇이 3 s 넘게 서 있던 구간과 그때 사건.
시각은 bag 첫 메시지 기준(관제 t와 거의 같다). 사용: a10.py <판 폴더>"""
import bisect
import json
import math
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RUN = Path(sys.argv[1])
M_E, Q2 = (1.645, 0.55), (1.66, 0.15)
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=str(RUN / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
want = [f"/pode{i}/{k}" for i in (1, 2, 3) for k in ("sim/truth", "cmd_vel")]
rd.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
tr = {r: [] for r in ("pode1", "pode2", "pode3")}
cmd = {r: [] for r in tr}
t0 = None
while rd.has_next():
    name, data, ts = rd.read_next()
    t0 = ts / 1e9 if t0 is None else t0
    t = ts / 1e9 - t0
    r = name.split("/")[1]
    msg = deserialize_message(data, get_message(types[name]))
    if name.endswith("truth"):
        if not tr[r] or t - tr[r][-1][0] >= 0.1:
            tr[r].append((t, msg.pose.pose.position.x, msg.pose.pose.position.y))
    else:
        cmd[r].append((t, msg.linear.x))
ev = []
for line in open(RUN / "fleet_record.jsonl"):
    d = json.loads(line)
    if "code" in d:
        ev.append((d["t"], d.get("robot", ""), d["code"], d.get("detail", "")))
print(f"t0 offset check: first fleet event t {ev[0][0]:.1f}")

print("== M_E -> Q2 legs (leave M_E within 0.05 m, reach Q2 within 0.03 m)")
for r in ("pode1", "pode2"):
    pts = tr[r]
    i = 0
    while i < len(pts):
        t, x, y = pts[i]
        if math.dist((x, y), M_E) < 0.10:
            j = i
            while j < len(pts) and math.dist(pts[j][1:], M_E) < 0.10:
                j += 1
            k = j
            while k < len(pts) and math.dist(pts[k][1:], Q2) > 0.05 and pts[k][0] - pts[j][0] < 60:
                k += 1
            if k < len(pts) and math.dist(pts[k][1:], Q2) <= 0.05:
                ts_, te = pts[j][0], pts[k][0]
                path = sum(math.dist(pts[n][1:], pts[n + 1][1:]) for n in range(j, k))
                cs = [c for tc, c in cmd[r] if ts_ <= tc <= te]
                slow = sum(1 for c in cs if abs(c) < 0.06) / max(1, len(cs))
                print(f"{r} {ts_:6.1f} -> {te:6.1f}: {te - ts_:5.1f} s for {path:.2f} m ({path / (te - ts_):.3f} m/s), "
                      f"cmd mean {sum(cs) / max(1, len(cs)):.3f} max {max(cs, default=0):.3f}, cmd < 0.06 for {slow:.0%}")
                for e in ev:
                    if e[1] == r and ts_ - 1 <= e[0] <= te + 1:
                        print(f"      {e[0]:6.1f} {e[2]} {e[3][:110]}")
                i = k
            else:
                i = j
        i += 1

print("== pode3 standing (moved < 2 cm in 2 s) for 3 s or more")
pts = tr["pode3"]
times = [p[0] for p in pts]
standing, start = [], None
for n, (t, x, y) in enumerate(pts):
    m = bisect.bisect_left(times, t - 2.0)
    still = t >= 2.0 and math.dist(pts[m][1:], (x, y)) < 0.02
    if still and start is None:
        start = (pts[m][0], x, y)
    if not still and start is not None:
        standing.append((start[0], t, start[1], start[2]))
        start = None
if start is not None:
    standing.append((start[0], pts[-1][0], start[1], start[2]))
total = 0.0
first_lap = next((e[0] for e in ev if e[2] == "CLEAN_LAP_START"), 0.0)
end = next((e[0] for e in ev if e[2] == "CLEAN_LAPS_END"), pts[-1][0])
for a, b, x, y in standing:
    if b - a < 3 or b < first_lap or a > end:
        continue
    total += b - a
    why = [e for e in ev if e[1] == "pode3" and a - 3 <= e[0] <= b]
    print(f"{a:6.1f}-{b:6.1f} ({b - a:5.1f} s) at ({x:.2f}, {y:.2f})")
    for e in why[:6]:
        print(f"      {e[0]:6.1f} {e[2]} {e[3][:120]}")
print(f"pode3 cleaning {first_lap:.1f} -> {end:.1f} s ({end - first_lap:.1f} s), standing 3 s+ total {total:.1f} s")
