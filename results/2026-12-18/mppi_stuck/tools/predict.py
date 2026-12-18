#!/usr/bin/env python3
"""predict.py <판>...: 기존 판(진행 검사 10 s)의 참 자세로, 진행 검사 시간을 줄였을 때 어디서 걸렸을지 센다.
제어기 세션(Received a goal ~ 끝 줄)마다 SimpleProgressChecker(반경 0.05 m)와 PoseProgressChecker(반경 0.05 m 또는 각 A)를 흉내 낸다.
걸리면 그 세션은 거기서 끝난 것으로 보고 같은 세션의 남은 부분은 새 기준점으로 이어 센다(실제로는 BT가 다시 보내므로 비슷하다)."""
import math, re, sys
from bisect import bisect_right
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
R = ["pode1", "pode2", "pode3"]
SPOT = (0.540, 0.238)
END = re.compile(r"Reached the goal!|Cancellation was successful|Failed to make progress|\[ERROR\]")
def load(folder):
    # 압축 안 된 bag(녹화기가 끝맺지 못해 reindex로 메타데이터만 다시 만든 판)은 압축 읽개가 받지 않는다
    reader = rb.SequentialCompressionReader() if "compression_mode: FILE" in (folder / "bag/metadata.yaml").read_text() else rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(folder / "bag"), storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name.endswith("/sim/truth")}
    truth = {r: [] for r in R}
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        if topic.endswith("/sim/truth"):
            m = deserialize_message(raw, types[topic]); s = m.header.stamp; q = m.pose.pose.orientation
            truth[topic.split("/")[1]].append((s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w)))
    return truth
def sessions(log, sim):
    out = {r: [] for r in R}; open_ = {}
    for m in re.finditer(r"^.*?\[(\d+\.\d+)\] \[(pode\d)\.controller_server\]: (.*)$", log, re.M):
        w, r, txt = float(m[1]), m[2], m[0]
        t = sim(w)
        if "Received a goal, begin computing" in txt:
            if r in open_: out[r].append((open_.pop(r), t, "next-goal"))
            open_[r] = t
        elif END.search(txt) and r in open_:
            out[r].append((open_.pop(r), t, "fail" if "Failed to make progress" in txt else ("err" if "[ERROR]" in txt else "end")))
    return out
def adiff(a, b): return abs((a - b + math.pi) % (2 * math.pi) - math.pi)
def simulate(tr, t0, t1, T, ang):
    fires = []; base = None
    i = bisect_right([x[0] for x in tr], t0)
    for t, x, y, yaw in tr[i:]:
        if t > t1: break
        if base is None or math.hypot(x - base[1], y - base[2]) > 0.05 or (ang and adiff(yaw, base[3]) > ang):
            base = (t, x, y, yaw); continue
        if t - base[0] > T:
            fires.append((t, x, y)); base = None
    return fires
for run in sys.argv[1:]:
    folder = Path.home() / "gz_runs/real1217_1218" / run
    truth = load(folder)
    log = open(folder / "launch.log", errors="replace").read()
    pairs = [(float(m[1]), float(m[2])) for m in re.finditer(r"\[(\d+\.\d+)\] \[recovery_probe\]: sim_time=([\d.]+)", log)]
    rate = (pairs[-1][0] - pairs[0][0]) / (pairs[-1][1] - pairs[0][1])
    def sim(w):
        w0, s0 = min(pairs, key=lambda p: abs(p[0] - w)); return s0 + (w - w0) / rate
    ss = sessions(log, sim)
    print(f"== {run}: sessions " + " ".join(f"{r}:{len(ss[r])}" for r in R) + "; real fails " + " ".join(f"{r}@{e:.1f}" for r in R for s, e, k in ss[r] if k == "fail"))
    for T, ang in [(10.0, 0), (4.0, 0), (3.5, 0), (3.0, 0), (3.5, 0.5), (3.0, 0.5)]:
        rows = []
        for r in R:
            for s, e, k in ss[r]:
                for t, x, y in simulate(truth[r], s, e, T, ang):
                    spot = math.hypot(x - SPOT[0], y - SPOT[1]) < 0.10
                    rows.append(f"{r}@{t:.1f}({x:.2f},{y:.2f}){'*' if spot else ''}")
        name = f"T{T}" + (f"+a{ang}" if ang else "")
        print(f"  {name}: {len(rows)} fires: " + " ".join(rows))
