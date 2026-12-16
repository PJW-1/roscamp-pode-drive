# ---- 녹화된 plan · plan_kept에서 그때 길이 바뀐 때를 센다:  recorded.py <bag.mcap> ----
import math
import sys
import time

import rosbag2_py
from nav_msgs.msg import Path
from rclpy.serialization import deserialize_message

from count import DRIVES, at, changes

hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t % 1 * 10)}"


def read(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/pode3/plan", "/pode3/plan_kept"]))
    out = {"/pode3/plan": [], "/pode3/plan_kept": []}
    while r.has_next():
        topic, raw, n = r.read_next()
        out[topic].append((n / 1e9, [(p.pose.position.x, p.pose.position.y)
                                     for p in deserialize_message(raw, Path).poses]))
    return out["/pode3/plan"], out["/pode3/plan_kept"]


if __name__ == "__main__":
    plan, kept = read(sys.argv[1])
    same = sum(len(a) == len(b) and all(math.dist(p, q) < 0.01 for p, q in zip(a, b))
               for (_, a), (_, b) in zip(plan, kept))
    print(f"plan {len(plan)} · plan_kept {len(kept)} · 둘이 같은 요청 {same}")
    for name, a, b, goal in DRIVES:
        g = [(t, way) for t, way in kept if at(a) - 0.2 <= t <= at(b) + 0.2]
        found = changes(g)
        print(f"달림 {name} {a} ~ {b} 목표 {goal} 요청 {len(g)} 바뀜 {len(found)} 옆 통로 {sum(c[4] for c in found)}")
        for t, d, x, y, side, old, new in found:
            print(f"    {hm(t)} {old:.2f} → {new:.2f} m, {d:.2f} m 벗어남, {x} → {y}{' *' if side else ''}")
    print("다섯 번 밖의 요청", sum(not any(at(a) - 0.2 <= t <= at(b) + 0.2 for _, a, b, _ in DRIVES) for t, _ in kept))
