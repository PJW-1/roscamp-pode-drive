#!/usr/bin/env python3
"""J 분석: jbag.py <판> <로봇> <t0> <t1>
cmd_vel 값, 세 로봇 참 자리, plan_kept 앞부분, 전역 비용 지도에서 로봇 앞 0.4 m 안의 막힌 칸(100)과
그 칸이 판 전체에서 얼마나 자주 막혔는지(늘 막힌 칸 = 지도 · 상자)를 적는다."""
import math, sys, pickle
from bisect import bisect_right
from pathlib import Path
import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

run, robot, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
folder = Path.home() / "gz_runs/real1217_1218" / run
reader = rb.SequentialCompressionReader()
reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
robots = ["pode1", "pode2", "pode3"]
truth = {r: [] for r in robots}; clock = []
cmd = []; plans = []; cms = []; freq = None; info = None; nfr = 0
while reader.has_next():
    topic, raw, ns = reader.read_next()
    parts = topic.split("/")
    if topic.endswith("/sim/truth"):
        m = deserialize_message(raw, types[topic]); s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        truth[parts[1]].append((t, p.x, p.y, 2 * math.atan2(q.z, q.w)))
        if parts[1] == robot: clock.append((ns, t))
    elif topic == f"/{robot}/cmd_vel":
        m = deserialize_message(raw, types[topic]); cmd.append((ns, m.linear.x, m.angular.z))
    elif topic == f"/{robot}/plan_kept":
        m = deserialize_message(raw, types[topic]); s = m.header.stamp
        plans.append((s.sec + s.nanosec * 1e-9, ns, [(p.pose.position.x, p.pose.position.y) for p in m.poses]))
    elif topic == f"/{robot}/global_costmap/costmap":
        m = deserialize_message(raw, types[topic]); s = m.header.stamp; t = s.sec + s.nanosec * 1e-9
        a = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        info = m.info
        if freq is None: freq = np.zeros(a.shape)
        freq += (a == 100); nfr += 1
        if t0 - 5 <= t <= t1 + 5: cms.append((t, ns, a))
keys = [c[0] for c in clock]
def simt(ns): return clock[max(0, bisect_right(keys, ns) - 1)][1]
cmd = [(simt(ns), v, w) for ns, v, w in cmd]
plans = [(simt(ns), pts) for st, ns, pts in plans]
def at(r, t):
    rows = truth[r]; i = bisect_right([x[0] for x in rows], t) - 1; return rows[max(0, i)]
res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
freq /= nfr
print(f"== {run} {robot} {t0}-{t1}; costmap frames {nfr}, res {res}")
print("-- cmd_vel in window (t v w), and stats")
win = [c for c in cmd if t0 <= c[0] <= t1]
for c in win[::max(1, len(win)//60)]: print(f"  {c[0]:.2f} v={c[1]:+.5f} w={c[2]:+.5f}")
if win:
    print(f"  n={len(win)} exact0={sum(1 for c in win if c[1]==0 and c[2]==0)} max|v|={max(abs(c[1]) for c in win):.5f} max|w|={max(abs(c[2]) for c in win):.5f}")
    gaps = [b[0]-a[0] for a, b in zip(win, win[1:])]; print(f"  max gap between cmds {max(gaps):.2f} s")
print("-- truth (1 s)")
t = t0
while t <= t1:
    print(f"  {t:.1f} " + " ".join(f"{r}:({at(r,t)[1]:.3f},{at(r,t)[2]:.3f},{math.degrees(at(r,t)[3]):.0f})" for r in robots))
    t += 1.0
print("-- plan_kept msgs in window (first pts)")
for tp, pts in plans:
    if t0 - 5 <= tp <= t1 + 2: print(f"  {tp:.2f} n={len(pts)} " + " ".join(f"({x:.2f},{y:.2f})" for x, y in pts[:12:2]))
print("-- global costmap lethal cells within 0.35 m of robot (truth), not usually lethal (freq<0.5)")
for t, ns, a in cms:
    me = at(robot, t)
    ys, xs = np.nonzero(a == 100)
    wx, wy = ox + (xs + .5) * res, oy + (ys + .5) * res
    d = np.hypot(wx - me[1], wy - me[2])
    sel = (d < 0.35) & (freq[ys, xs] < 0.5)
    cells = []
    for x, y, f in zip(wx[sel], wy[sel], freq[ys[sel], xs[sel]]):
        near = min((math.hypot(x - at(r, t)[1], y - at(r, t)[2]), r) for r in robots if r != robot)
        cells.append(f"({x:.3f},{y:.3f} f{f:.2f} {near[1][-1]}{near[0]:.2f})")
    print(f"  {t:.1f} me=({me[1]:.3f},{me[2]:.3f}) n={len(cells)} " + " ".join(cells[:14]))
pickle.dump(dict(cmd=cmd, truth=truth, plans=plans), open(f"/tmp/jbag_{run}_{robot}.pkl", "wb"))
