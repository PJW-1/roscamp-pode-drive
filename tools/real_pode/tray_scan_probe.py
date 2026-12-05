#!/usr/bin/env python3
# ---- 로봇이 자유 공간에 서 있을 때 scan을 N장 받아, 가까운(몸 가까이) 점의 각도·거리 덩어리를 적는다 ----
# 트레이 기둥 거르개(tray_windows, tray_max_range_m)에 줄 값을 읽는 도구다. 각은 라이다 scan 각(도).
import argparse
import math
import sys
import time

import numpy as np

MARGIN_DEG = 1.0
MARGIN_M = 0.03


def _wrap_deg(a):
    return math.degrees(math.atan2(math.sin(a), math.cos(a)))


# ---- scan 목록(같은 빔 수와 각도)에서 near_m보다 가까운 점의 덩어리를 찾는다 ----
def find_clusters(scans, angle_min, angle_increment, near_m, min_fraction=0.5):
    r = np.asarray(scans, dtype=float)
    n = r.shape[1]
    finite = np.isfinite(r)
    near = finite & (r < near_m) & (r > 0.0)
    fraction = near.mean(axis=0)
    hit = fraction >= min_fraction
    ranges = np.where(near, r, np.nan)
    runs, i = [], 0
    while i < n:
        if hit[i]:
            j = i
            while j + 1 < n and hit[j + 1]:
                j += 1
            runs.append([i, j])
            i = j + 1
        else:
            i += 1
    full = abs(angle_increment * n - 2.0 * math.pi) < 2.0 * abs(angle_increment)
    if full and len(runs) > 1 and runs[0][0] == 0 and runs[-1][1] == n - 1:
        runs[0][0] = runs.pop()[0] - n  # 마지막 덩어리와 첫 덩어리는 한 덩어리(±180도를 지난다)
    out = []
    for lo, hi in runs:
        idx = np.arange(lo, hi + 1) % n
        values = ranges[:, idx]
        out.append({
            "beams": len(idx),
            "angle_lo_deg": _wrap_deg(angle_min + angle_increment * lo),
            "angle_hi_deg": _wrap_deg(angle_min + angle_increment * hi),
            "r_min": float(np.nanmin(values)), "r_median": float(np.nanmedian(values)),
            "r_max": float(np.nanmax(values)),
            "hit_fraction": float(fraction[idx].mean()),
        })
    return out


# ---- 덩어리에서 거르개 값 제안(여유: 각 MARGIN_DEG, 거리 MARGIN_M) ----
def suggest(clusters):
    if not clusters:
        return "", 0.0
    wins = []
    for c in clusters:
        # 여유가 ±180도를 넘으면 감긴다(lo > hi인 창이 된다)
        lo = _wrap_deg(math.radians(c["angle_lo_deg"] - MARGIN_DEG))
        hi = _wrap_deg(math.radians(c["angle_hi_deg"] + MARGIN_DEG))
        wins.append(f"{lo:.1f},{hi:.1f}")
    return ";".join(wins), max(c["r_max"] for c in clusters) + MARGIN_M


def main(argv):
    p = argparse.ArgumentParser(description="record N scans of a standing robot and list the"
                                            " near-point clusters (self-body candidates)")
    p.add_argument("--ns", default="pode1")
    p.add_argument("--scans", type=int, default=50, help="how many scans to record")
    p.add_argument("--near", type=float, default=0.25, help="clusters closer than this (m)")
    p.add_argument("--min-fraction", type=float, default=0.5,
                   help="a beam counts if it is near in at least this fraction of the scans")
    p.add_argument("--timeout", type=float, default=30.0)
    args = p.parse_args(argv)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("tray_scan_probe")
    scans, geometry = [], {}

    def on_scan(m):
        if geometry and (len(m.ranges) != geometry["n"]):
            return
        geometry.update(n=len(m.ranges), angle_min=m.angle_min, inc=m.angle_increment,
                        frame=m.header.frame_id)
        scans.append(list(m.ranges))

    topic = f"/{args.ns}/scan"
    node.create_subscription(LaserScan, topic, on_scan, qos_profile_sensor_data)
    end = time.monotonic() + args.timeout
    try:
        while len(scans) < args.scans and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    if len(scans) < args.scans:
        print(f"only {len(scans)} of {args.scans} scans on {topic} in {args.timeout} s")
        return 1
    clusters = find_clusters(scans, geometry["angle_min"], geometry["inc"], args.near,
                             args.min_fraction)
    print(f"{topic} frame {geometry['frame']}: {len(scans)} scans, {geometry['n']} beams,"
          f" near < {args.near} m in >= {args.min_fraction:.0%} of the scans")
    if not clusters:
        print("no near cluster: nothing to filter (is the robot standing in free space?)")
        return 0
    print("angle_lo..angle_hi (deg, lidar scan angle) | beams | r min / median / max (m) | hit")
    for c in clusters:
        print(f"{c['angle_lo_deg']:8.1f} .. {c['angle_hi_deg']:6.1f} | {c['beams']:3d} |"
              f" {c['r_min']:.3f} / {c['r_median']:.3f} / {c['r_max']:.3f} | {c['hit_fraction']:.0%}")
    windows, rng = suggest(clusters)
    print(f"suggested (margin {MARGIN_DEG} deg, {MARGIN_M} m; check against the robot):")
    print(f'TRAY_FILTER=1 TRAY_WINDOWS="{windows}" TRAY_MAX_RANGE_M={rng:.2f}')
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
