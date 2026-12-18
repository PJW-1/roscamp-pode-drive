#!/usr/bin/env python3
"""jstall.py <판>...: 주행 제어기가 명령을 내는 동안(cmd_vel 간격 0.3 s 안) |v|<0.01 m/s · |w|<0.05 rad/s가
3 s 넘게 이어진 구간. 자리 · 방향(참), 가장 가까운 다른 로봇, 그 구간 끝 ±1 s의 'Failed to make progress',
그때 pode_fsm 상태를 적는다."""
import math, re, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
R = ["pode1", "pode2", "pode3"]
for run in sys.argv[1:]:
    folder = Path.home() / "gz_runs/real1217_1218" / run
    reader = rb.SequentialCompressionReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    truth = {r: [] for r in R}; clock = []; cmd = {r: [] for r in R}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        p = topic.split("/")
        if topic.endswith("/sim/truth"):
            m = deserialize_message(raw, types[topic]); s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
            q = m.pose.pose.orientation
            truth[p[1]].append((t, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)))
            if p[1] == "pode1": clock.append((ns, t))
        elif topic.endswith("/cmd_vel"):
            m = deserialize_message(raw, types[topic]); cmd[p[1]].append((ns, m.linear.x, m.angular.z))
    keys = [c[0] for c in clock]
    simt = lambda ns: clock[max(0, bisect_right(keys, ns) - 1)][1]
    tk = {r: [x[0] for x in truth[r]] for r in R}
    at = lambda r, t: truth[r][max(0, bisect_right(tk[r], t) - 1)]
    log = open(folder / "launch.log", errors="replace").read()
    pairs = [(float(m[1]), float(m[2])) for m in re.finditer(r"\[(\d+\.\d+)\] \[recovery_probe\]: sim_time=([\d.]+)", log)]
    rate = (pairs[-1][0] - pairs[0][0]) / (pairs[-1][1] - pairs[0][1])
    def sim(w):
        w0, s0 = min(pairs, key=lambda p: abs(p[0] - w)); return s0 + (w - w0) / rate
    fails = [(sim(float(m[1])), m[2]) for m in re.finditer(r"\[(\d+\.\d+)\] \[(pode\d)\.controller_server\]: Failed to make progress", log)]
    print(f"== {run}: failed-to-make-progress {len(fails)}: " + " ".join(f"{r}@{t:.1f}" for t, r in fails))
    for r in R:
        c = [(simt(ns), v, w) for ns, v, w in cmd[r]]
        start = None
        for i, (t, v, w) in enumerate(c):
            quiet = abs(v) < 0.01 and abs(w) < 0.05 and (i == 0 or t - c[i - 1][0] < 0.3)
            if quiet and start is None: start = t
            end_here = (not quiet) or i == len(c) - 1
            if start is not None and end_here:
                if t - start > 3.0:
                    x = at(r, start); y = at(r, t)
                    near = min((math.hypot(at(o, start)[1] - x[1], at(o, start)[2] - x[2]), o) for o in R if o != r)
                    nearm = min(math.hypot(at(o, tt)[1] - x[1], at(o, tt)[2] - x[2]) for o in R if o != r for tt in (start, (start + t) / 2, t))
                    f = [f"{ft:.1f}" for ft, fr in fails if fr == r and start - 1 <= ft <= t + 1]
                    print(f"  {r} {start:.1f}-{t:.1f} ({t - start:.1f} s) at ({x[1]:.3f},{x[2]:.3f},{math.degrees(x[3]):.0f}deg) moved {math.hypot(y[1]-x[1], y[2]-x[2])*100:.1f} cm; nearest {near[1]} {near[0]:.2f} m (min over win {nearm:.2f}); fail@{f}")
                start = None
