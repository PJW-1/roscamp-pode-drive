#!/usr/bin/env python3
"""실물 주행 bag의 tf · odom으로, 자세 중계를 켰을 때 FSM과 aisle_first가 보는 자세 · 속도가 얼마나 달라지는지 센다.

    python3 relay_delay.py <bag 폴더> --ns pode3

판단 시각마다 "바로 받을 때"(그 시각까지 온 마지막 변환)와 "중계로 받을 때"(그 시각까지 중계가 낸 마지막 메시지)를 견준다.
중계 타이머와 판단 타이머의 엇갈림은 알 수 없으므로 여러 위상으로 되풀이한다. 통신 지연은 넣지 않는다.
"""
import argparse
import bisect
import math
import subprocess
import tempfile
from pathlib import Path

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(folder, ns):
    tmp = None
    files = sorted(folder.glob("*.mcap"))
    if not files:
        tmp = tempfile.TemporaryDirectory()
        for z in sorted(folder.glob("*.mcap.zst")):
            out = Path(tmp.name) / z.name[:-4]
            subprocess.run(["zstd", "-q", "-d", str(z), "-o", str(out)], check=True)
            files.append(out)
    m2o, o2b, odom = [], [], []
    for f in files:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(f), storage_id="mcap"),
               rosbag2_py.ConverterOptions("", ""))
        r.set_filter(rosbag2_py.StorageFilter(topics=[f"/{ns}/tf", f"/{ns}/odom"]))
        while r.has_next():
            topic, data, t = r.read_next()
            if topic.endswith("/odom"):
                v = deserialize_message(data, Odometry).twist.twist
                odom.append((t / 1e9, v.linear.x, v.angular.z))
                continue
            for tr in deserialize_message(data, TFMessage).transforms:
                x = tr.transform
                row = (t / 1e9, x.translation.x, x.translation.y, yaw(x.rotation))
                if tr.child_frame_id == "odom":
                    m2o.append(row)
                elif tr.child_frame_id == "base_footprint":
                    o2b.append(row)
    return [sorted(v) for v in (m2o, o2b, odom)]


def last(rows, times, t):
    i = bisect.bisect_right(times, t) - 1
    return rows[i] if i >= 0 else None


def pose(m, o):
    c, s = math.cos(m[3]), math.sin(m[3])
    return m[1] + c * o[1] - s * o[2], m[2] + s * o[1] + c * o[2], m[3] + o[3]


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, round(p * (len(v) - 1)))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag", type=Path)
    ap.add_argument("--ns", default="pode3")
    a = ap.parse_args()
    m2o, o2b, odom = read(a.bag, a.ns)
    ts = [[r[0] for r in v] for v in (m2o, o2b, odom)]
    start, end = max(t[0] for t in ts) + 1, min(t[-1] for t in ts) - 1
    moving = [r for r in odom if abs(r[1]) > 0.02 or abs(r[2]) > 0.1]
    print(f"{a.bag.name}: {end - start:.0f} s, odom->base {len(o2b)}개, map->odom {len(m2o)}개, "
          f"움직인 odom {100 * len(moving) / len(odom):.0f} %, "
          f"최고 {max(abs(r[1]) for r in odom):.3f} m/s · {max(abs(r[2]) for r in odom):.2f} rad/s")
    for who, tick, relay in (("pode_fsm(판단 20 Hz, 중계 20 Hz)", 0.05, 0.05),
                             ("aisle_first(판단 5 Hz, 중계 10 Hz)", 0.2, 0.1)):
        base, extra, v_diff, w_diff = [], [], [], []
        turn = []
        for phase in range(5):
            n, t = 0, start
            while t < end:
                sent = start - 1 + math.floor((t - (start - 1) - phase * relay / 5) / relay) * relay \
                    + phase * relay / 5
                direct = [last(v, x, t) for v, x in zip((m2o, o2b, odom), ts)]
                late = [last(v, x, sent) for v, x in zip((m2o, o2b, odom), ts)]
                if all(direct) and all(late) and (abs(direct[2][1]) > 0.02
                                                  or abs(direct[2][2]) > 0.1):
                    p, q = pose(*direct[:2]), pose(*late[:2])
                    base.append(direct[1][0] - late[1][0])
                    extra.append(math.hypot(p[0] - q[0], p[1] - q[1]))
                    d = (p[2] - q[2] + math.pi) % (2 * math.pi) - math.pi
                    turn.append(abs(math.degrees(d)))
                    v_diff.append(abs(direct[2][1] - late[2][1]))
                    w_diff.append(abs(direct[2][2] - late[2][2]))
                n += 1
                t = start + n * tick
        print(f"  {who}: 움직일 때 표본 {len(extra)}")
        for label, v, k, unit in (("더 늦은 시간", base, 1000, "ms"), ("위치 차이", extra, 100, "cm"),
                                  ("방향 차이", turn, 1, "도"), ("속도 차이", v_diff, 100, "cm/s"),
                                  ("회전 속도 차이", w_diff, 1, "rad/s")):
            print(f"    {label}: 평균 {k * sum(v) / len(v):.2f} · p95 {k * pct(v, .95):.2f}"
                  f" · 최대 {k * max(v):.2f} {unit}")


if __name__ == "__main__":
    main()
