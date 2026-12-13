"""운반 로봇이 남쪽 진열대 동쪽 끝과 WORK_DOCK 사이 길목(x 1.574~1.78, y 0.30~0.56)을 지날 때 걸린 시간과 속도."""
import json, math, sys
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
RUN = Path(sys.argv[1])
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=str(RUN / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in rd.get_all_topics_and_types()}
want = [f"/pode{i}/{k}" for i in (1, 2) for k in ("sim/truth", "cmd_vel")]
rd.set_filter(rosbag2_py.StorageFilter(topics=want))
inbox = lambda x, y: 1.574 <= x <= 1.78 and 0.30 <= y <= 0.56
cur, cmds, t0 = {}, {"pode1": [], "pode2": []}, None
ev = [json.loads(l) for l in open(RUN / "fleet_record.jsonl")]
ev = [(d["t"], d.get("robot"), d["code"], d.get("detail", "")) for d in ev if "code" in d]
while rd.has_next():
    name, data, ts = rd.read_next()
    t0 = ts / 1e9 if t0 is None else t0
    t = ts / 1e9 - t0
    r = name.split("/")[1]
    m = deserialize_message(data, get_message(types[name]))
    if name.endswith("cmd_vel"):
        cmds[r].append((t, m.linear.x, m.angular.z)); continue
    x, y = m.pose.pose.position.x, m.pose.pose.position.y
    c = cur.get(r)
    if inbox(x, y):
        if c is None:
            c = cur[r] = {"a": t, "p": (x, y), "len": 0.0, "last": (x, y), "ya": y}
        c["len"] += math.dist(c["last"], (x, y)); c["last"] = (x, y); c["b"] = t; c["yb"] = y
    elif c is not None:
        cs = [v for tc, v, w in cmds[r] if c["a"] <= tc <= c["b"]]
        ws = [abs(w) for tc, v, w in cmds[r] if c["a"] <= tc <= c["b"]]
        dt = max(1e-3, c["b"] - c["a"])
        print(f"{r} {c['a']:6.1f}-{c['b']:6.1f} ({dt:4.1f} s) y {c['ya']:.2f}->{c['yb']:.2f} {c['len']:.2f} m "
              f"{c['len']/dt:.3f} m/s | cmd v mean {sum(cs)/max(1,len(cs)):.3f}, |w| mean {sum(ws)/max(1,len(ws)):.2f}, "
              f"v<0.03 {sum(1 for v in cs if abs(v)<0.03)/max(1,len(cs)):.0%}")
        for e in ev:
            if e[1] == r and c["a"] - 2 <= e[0] <= c["b"] + 1:
                print(f"      {e[0]:6.1f} {e[2]} {e[3][:100]}")
        cur[r] = None
