#!/usr/bin/env python3
"""녹화한 라이다 · 바퀴 TF를 진짜 pode_scan_deskew 노드에 흘려 편 스캔을 남기고, 오프라인 계산(replay.flat)과 견준다.

    ROS_DOMAIN_ID=<쓰지 않는 번호> python3 deskew.py run <bag> <로봇 이름> <out.npz>
    python3 deskew.py check <자료 폴더> <편 스캔 폴더> <bag 이름 ...>
    python3 deskew.py judge <sweep 결과.json> <끔 묶음 이름> <켬 묶음 이름>
    ROS_DOMAIN_ID=<쓰지 않는 번호> python3 deskew.py cpu <bag> <로봇 이름> [초]     # 실제 속도로 흘려 잰다
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import bagdata as bd
import numpy as np


class Feeder:
    """노드를 띄우고 바퀴 TF · 스캔을 넣고 편 스캔을 받는다."""

    def __init__(self, ns):
        import rclpy
        from ament_index_python.packages import get_package_prefix
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        self.rclpy, self.TF, self.TFs, self.Scan = rclpy, TransformStamped, TFMessage, LaserScan
        self.stamp = lambda t: Time(nanoseconds=int(round(t * 1e9))).to_msg()
        rclpy.init()
        self.node = rclpy.create_node("deskew_feeder", namespace=ns)
        self.got = []
        self.node.create_subscription(LaserScan, f"/{ns}/scan", self.got.append, 50)
        self.tf_pub = self.node.create_publisher(TFMessage, f"/{ns}/tf", 100)
        self.st_pub = self.node.create_publisher(
            TFMessage, f"/{ns}/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scan_pub = self.node.create_publisher(LaserScan, f"/{ns}/scan_raw", 10)
        self.proc = subprocess.Popen([f"{get_package_prefix('pode_scan_deskew')}/lib/pode_scan_deskew/scan_deskew",
                                      "--ros-args", "-r", f"__ns:=/{ns}"], start_new_session=True)
        self.st_pub.publish(TFMessage(transforms=[self.tf("base_footprint", "rplidar_link", 0, -0.017, 0, math.pi)]))
        end = time.monotonic() + 20
        while time.monotonic() < end and not (self.scan_pub.get_subscription_count() and self.tf_pub.get_subscription_count()
                                              and self.node.count_publishers(f"/{ns}/scan")):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.spin(1.0)

    def tf(self, parent, child, t, x, y, yaw):
        m = self.TF()
        m.header.stamp, m.header.frame_id, m.child_frame_id = self.stamp(t), parent, child
        m.transform.translation.x, m.transform.translation.y = float(x), float(y)
        m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return m

    def send_tf(self, o):
        self.tf_pub.publish(self.TFs(transforms=[self.tf("odom", "base_footprint", o[0], *o[1:4])]))

    def send_scan(self, d, k):
        m = self.Scan()
        n = d.ranges.shape[1]
        m.header.stamp, m.header.frame_id = self.stamp(d.scan_t[k, 0]), "rplidar_link"
        m.angle_min, m.angle_increment, m.angle_max = float(d.head[0]), float(d.head[1]), -float(d.head[0])
        m.scan_time, m.range_min, m.range_max = float(d.scan_t[k, 1]), 0.05, 40.0
        m.time_increment = m.scan_time / (n - 1)
        m.ranges, m.intensities = d.ranges[k].tolist(), [0.0] * n
        self.scan_pub.publish(m)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.01)

    def close(self):
        os.killpg(self.proc.pid, signal.SIGINT)
        self.proc.wait(10)
        self.node.destroy_node()
        self.rclpy.shutdown()


def run(bag, ns, out):
    d = bd.load(bag, ns)
    f = Feeder(ns)
    flat, done, i = d.ranges.copy(), np.zeros(len(d.ranges), bool), 0
    try:
        for k, (t, span) in enumerate(d.scan_t[:, :2]):
            need = np.searchsorted(d.odom[:, 0], t + span + 0.002) + 1  # 마지막 빔보다 늦은 TF까지
            i = max(i, np.searchsorted(d.odom[:, 0], t) - 10)
            while i < min(need, len(d.odom)):
                f.send_tf(d.odom[i])
                i += 1
            f.got.clear()
            f.send_scan(d, k)
            end = time.monotonic() + 0.5
            while not f.got and time.monotonic() < end:
                f.rclpy.spin_once(f.node, timeout_sec=0.05)
            hit = [m for m in f.got if abs(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t) < 1e-3]
            if hit:
                flat[k], done[k] = hit[0].ranges, hit[0].time_increment == 0.0
    finally:
        f.close()
    np.savez_compressed(out, ranges=flat, done=done)
    print(f"{Path(out).stem}: 스캔 {len(done)}, 편 것 {done.sum()}, 그대로 둔 것 {(~done).sum()}")


def check(data, folder, names):
    import replay
    print("| bag | 편 스캔 | 양쪽에 값이 있는 빔의 차이 중앙값 · 99 % · 최대 (cm) | 한쪽에만 있는 빔 % | 그중 도는 동안(0.3 rad/s 넘게) 99 % (cm) · 한쪽만 % |\n|---|---|---|---|---|")
    for b in names:
        d, z = bd.load(data / "bags" / b, b[-5:]), np.load(folder / f"{b}.npz")
        ks = np.flatnonzero(z["done"])
        A, B = z["ranges"][ks], np.array([replay.flat(d, k) for k in ks])
        turning = np.abs(np.interp(d.scan_t[ks, 0] + 0.05, d.odom[:, 0], d.odom[:, 5])) > 0.3
        fa, fb = np.isfinite(A), np.isfinite(B)

        def stat(m):
            e = 100 * np.abs(A[m] - B[m])[fa[m] & fb[m]]
            return e, 100 * (fa[m] ^ fb[m]).sum() / (fa[m] | fb[m]).sum()
        e, one = stat(np.ones(len(ks), bool))
        et, onet = stat(turning)
        print(f"| {b} | {len(ks)} / {len(z['done'])} | {np.median(e):.3f} · {np.percentile(e, 99):.3f} · {e.max():.1f} | {one:.2f} |"
              f" {np.percentile(et, 99):.3f} · {onet:.2f} |")


def paired(off, on, key):
    """{시각: 값}을 같은 시작끼리 짝지어 되풀이를 평균한 (끔, 켬) 목록."""
    a, b = {}, {}
    for x, y in zip(off, on):
        for t in x[key].keys() & y[key].keys():
            a.setdefault(t, []).append(x[key][t])
            b.setdefault(t, []).append(y[key][t])
    ks = sorted(a)
    return np.array([np.mean(a[t]) for t in ks]), np.array([np.mean(b[t]) for t in ks])


def judge(path, off, on):
    import score as sc
    r = json.loads(Path(path).read_text())
    A, B = r[off], r[on]
    counts = {b: (len(A.get(b, [])), len(B.get(b, []))) for b in A.keys() | B.keys()}
    if len({n for c in counts.values() for n in c}) != 1:  # 재생이 하나라도 빠지면 시작이 다른 것끼리 짝지어진다
        raise SystemExit(f"되풀이 수가 다르다(끔, 켬): {counts}")
    print("| bag | 코너 뒤 방향 오차 끔 → 켬 (도) | 차이 ± 표준오차 | 자리 오차 끔 → 켬 (cm) | 차이 ± 표준오차 | 위치 잃음 끔 · 켬 |\n|---|---|---|---|---|---|")
    total = {"corner_at": [], "piece_at": []}
    lost = [sum(int(x["lost"]) for b in R for x in R[b]) for R in (A, B)]
    for b in A:
        row = []
        for key in total:
            x, y = paired(A[b], B[b], key)
            total[key].append((x, y))
            row.append((x.mean(), y.mean(), *sc.mean_se(y - x), len(x)))
        n = [sum(int(x["lost"]) for x in R[b]) for R in (A, B)]
        print(f"| {b} | " + " | ".join(f"{p:.2f} → {q:.2f} ({m}개) | {e:+.2f} ± {s:.2f}" for p, q, e, s, m in row) + f" | {n[0]} · {n[1]} |")
    ok = lost[1] == 0
    for key, name in (("corner_at", "1. 코너 뒤 방향 오차(도)"), ("piece_at", "2. 자리 오차(cm)")):
        x, y = (np.concatenate(v) for v in zip(*total[key]))
        e, s = sc.mean_se(y - x)
        good = e < -2 * s if key == "corner_at" else e <= 2 * s
        ok &= bool(good)
        print(f"{name}: {x.mean():.2f} → {y.mean():.2f} ({len(x)}개), 차이 {e:+.3f} ± {s:.3f} -> {'통과' if good else '미달'}")
    print(f"3. 위치 잃음: 끔 {lost[0]}번, 켬 {lost[1]}번 -> {'통과' if lost[1] == 0 else '미달'}")
    print("판정:", "합격" if ok else "미달")


def cpu(bag, ns, seconds):
    """바퀴 TF(약 30 Hz) · map → odom(10 Hz)과 스캔(10 Hz)을 찍힌 간격대로 흘리며 노드가 쓴 CPU를 잰다."""
    d = bd.load(bag, ns)
    f = Feeder(ns)
    tick, used = os.sysconf("SC_CLK_TCK"), lambda: sum(map(int, Path(f"/proc/{f.proc.pid}/stat").read_text().rsplit(")", 1)[1].split()[11:13]))
    try:
        t0 = max(d.scan_t[0, 0], d.odom[0, 0]) + 60
        ev = [(t + s, 1, k) for k, (t, s) in enumerate(d.scan_t[:, :2])] + [(o[0] + 0.001, 0, k) for k, o in enumerate(d.odom)]
        ev = sorted(e for e in ev if t0 <= e[0] < t0 + seconds)
        a, u0 = time.monotonic(), used()
        wait, sent = [], {}
        for t, kind, k in ev:
            while time.monotonic() - a < t - t0:
                f.rclpy.spin_once(f.node, timeout_sec=max(min(t - t0 - time.monotonic() + a, 0.005), 0))
                now = time.monotonic()
                for m in f.got:
                    wait.append(now - sent.pop(round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3), now))
                f.got.clear()
            if kind:
                sent[round(d.scan_t[k, 0], 3)] = time.monotonic()
                f.send_scan(d, k)
            else:
                f.send_tf(d.odom[k])
                if k % 3 == 0:
                    f.tf_pub.publish(f.TFs(transforms=[f.tf("map", "odom", d.odom[k, 0], 0, 0, 0)]))
        took = time.monotonic() - a
        rss = int(Path(f"/proc/{f.proc.pid}/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1e6
        print(f"{Path(bag).name}: {took:.0f} s, 노드 CPU 한 코어의 {100 * (used() - u0) / tick / took:.2f} %, 메모리 {rss:.0f} MB,"
              f" 편 스캔 {len(wait)}개, 늦어진 시간 중앙값 {1e3 * np.median(wait):.0f} ms · 99 % {1e3 * np.percentile(wait, 99):.0f} ms")
    finally:
        f.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, args in (("run", ("bag", "ns", "out")), ("check", ("data", "folder", "names")),
                       ("judge", ("path", "off", "on")), ("cpu", ("bag", "ns", "seconds"))):
        p = sub.add_parser(name)
        for x in args:
            p.add_argument(x, **({"nargs": "+"} if x == "names" else
                                 {"nargs": "?", "type": float, "default": 60.0} if x == "seconds" else
                                 {"type": Path} if x in ("data", "folder") else {}))
    a = vars(ap.parse_args())
    globals()[a.pop("cmd")](**a)
