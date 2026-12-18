#!/usr/bin/env python3
"""fails_where.py <판 폴더>... [--watch 로봇@시작초+길이초]: 운반 로봇의 'Failed to make progress'가 걸린 때(시뮬 초)와 그때 참 자리,
갇힌 점 (0.540, 0.238)까지 거리를 적는다(plan.md 5절 기록). 로그 시각(시스템 시간)은 bag의 /pode1/sim/truth 받은 시각으로 시뮬 초에 맞춘다.
--watch: 그 구간 동안 참 자리 · 방향의 처음 · 끝 · 움직인 거리와 cmd_vel 수(제어기가 몰았는지)를 적는다."""
import math
import re
import sys
from bisect import bisect_right
from pathlib import Path

import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

SPOT, CARRIERS = (0.540, 0.238), ("pode1", "pode2")
args = [a for a in sys.argv[1:] if not a.startswith("--watch")]
watch = [a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--watch=")]
for arg in args:
    folder = Path(arg)
    reader = rb.SequentialCompressionReader() if "compression_mode: FILE" in (folder / "bag/metadata.yaml").read_text() else rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    want = [t for t in reader.get_all_topics_and_types() if t.name.endswith(("/sim/truth", "/cmd_vel"))]
    types = {t.name: get_message(t.type) for t in want}
    truth, cmd, clock = {r: [] for r in CARRIERS}, {r: [] for r in CARRIERS}, []
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        r = topic.split("/")[1]
        if topic not in types or r not in CARRIERS and not topic.endswith("/sim/truth"):
            continue
        m = deserialize_message(raw, types[topic])
        if topic.endswith("/sim/truth"):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if r == "pode1":
                clock.append((ns * 1e-9, t))
            if r in CARRIERS:
                q = m.pose.pose.orientation
                truth[r].append((t, m.pose.pose.position.x, m.pose.pose.position.y, math.degrees(2 * math.atan2(q.z, q.w))))
        else:
            cmd[r].append(ns * 1e-9)
    keys = [c[0] for c in clock]

    def simt(wall):
        return clock[max(0, bisect_right(keys, wall) - 1)][1]

    def pose(r, t):
        tr = truth[r]
        return tr[max(0, bisect_right([p[0] for p in tr], t) - 1)]

    log = (folder / "launch.log").read_text(errors="replace")
    print(f"== {folder.name}")
    for m in re.finditer(r"\[(pode[12])\.controller_server\]: Failed to make progress", log):
        line_start = log.rfind("\n", 0, m.start()) + 1
        wall = float(re.search(r"\[(\d+\.\d+)\]", log[line_start:m.start()])[1])
        r = m[1]
        t, x, y, a = pose(r, simt(wall))
        print(f"  {r} fail at sim {t:.1f} s: ({x:.3f}, {y:.3f}) yaw {a:.0f}, {math.dist((x, y), SPOT):.3f} m from the stall spot")
    for w in watch:
        r, rest = w.split("@"); t0, span = map(float, rest.split("+"))
        seg = [p for p in truth[r] if t0 <= p[0] <= t0 + span]
        walls = [c for c in cmd[r] if t0 <= simt(c) <= t0 + span]
        path = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(seg, seg[1:]))
        turn = max(p[3] for p in seg) - min(p[3] for p in seg)
        print(f"  watch {r} {t0:.1f}+{span:.1f}: from ({seg[0][1]:.3f}, {seg[0][2]:.3f}) yaw {seg[0][3]:.0f} to ({seg[-1][1]:.3f}, {seg[-1][2]:.3f}) "
              f"yaw {seg[-1][3]:.0f}, path {path:.3f} m, yaw span {turn:.0f} deg, cmd_vel {len(walls)} ({len(walls) / span:.1f} Hz)")
