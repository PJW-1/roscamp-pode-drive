"""실물 기록의 남은 거리 예측 오차. 실물 로봇은 move_plan을 보내지 않았으므로 관제 기록만으로 잰다.

    python3 real_eta.py --record NAME=fleet_record.jsonl ... [--bag NAME:ROBOT=file.mcap ...] --json out.json

예측: 직선(받은 자세 -> 조각 끝 점), follow_path는 명령 꺾은선, nav_goal은 로봇 피드백의 Nav2
distance_remaining, bag이 있으면 /<로봇>/plan(Nav2 전역 경로)을 leg_left와 같은 검사로 골라 잰 길이.
달린 거리는 관제가 받은 자세(on_robot_state) 자취의 길이다. bag 시각은 amcl_pose와 받은 자세를 맞춰
어긋남을 찾는다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from eta_err import Track  # noqa: E402
from record_legs import finish, legs_from_record  # noqa: E402

PLAN_MAX_AGE_S = 60.0  # clean_plan_max_age_s 기본값
PLAN_OFF_M = 0.15  # clean_plan_off_m 기본값


def read_bag(path, robot):
    import rosbag2_py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Path as NavPath
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    amcl_t, plan_t = f"/{robot}/amcl_pose", f"/{robot}/plan"
    reader.set_filter(rosbag2_py.StorageFilter(topics=[amcl_t, plan_t]))
    amcl, plans = [], []
    while reader.has_next():
        topic, data, t = reader.read_next()
        t *= 1e-9
        if topic == amcl_t:
            p = deserialize_message(data, PoseWithCovarianceStamped).pose.pose.position
            amcl.append((t, p.x, p.y))
        else:
            m = deserialize_message(data, NavPath)
            pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
            plans.append((t, pts))
    # 색인 없는 bag은 파일 순서로 읽히므로 시각 순으로 맞춘다
    return sorted(amcl), sorted(plans, key=lambda p: p[0])


def clock_offset(amcl, recv):
    """bag 시각 + 어긋남 = 기록 시각이 되는 어긋남(s). 받은 자세와의 거리 중앙값이 가장 작은 값."""
    best = (math.inf, None)
    for k in range(-600, 601):
        off = k * 0.01
        gaps = sorted(math.dist((x, y), recv.pose(t + off)) for t, x, y in amcl[::3]
                      if recv.covers(t + off, t + off))
        if len(gaps) > 20:
            best = min(best, (gaps[len(gaps) // 2], off))
    return best[1], best[0]


def plan_left(pts, here):
    """leg_left와 같은 방식: 가장 가까운 구간을 찾고 지금 자리부터 그 뒤 점들까지의 길이. 멀면 None."""
    pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(pts[i - 1], p) > 1e-9]
    if len(pts) < 2:
        return None

    def gap(a, b):
        span = math.dist(a, b)
        t = 0.0 if span == 0 else max(0.0, min(1.0, ((here[0] - a[0]) * (b[0] - a[0])
                                                     + (here[1] - a[1]) * (b[1] - a[1])) / span ** 2))
        return math.dist(here, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))

    i = min(range(len(pts) - 1), key=lambda j: gap(pts[j], pts[j + 1]))
    if gap(pts[i], pts[i + 1]) > PLAN_OFF_M:
        return None
    way = [here, *pts[i + 1:]]
    return sum(math.dist(a, b) for a, b in zip(way, way[1:]))


def add_plans(samples, plans, off, robot):
    """nav_goal 표본마다 그 조각이 보인 뒤 받은 마지막 plan을 검사해 plan_m을 붙인다."""
    times = [t + off for t, _ in plans]
    start = {}
    for s in sorted(samples, key=lambda s: s["t"]):
        start.setdefault((s["order_id"], s["seq"]), s["t"])
    used = 0
    for s in samples:
        if s["robot"] != robot or s["mode"] != "nav_goal":
            continue
        i = bisect.bisect_right(times, s["t"]) - 1
        if i < 0 or times[i] < start[(s["order_id"], s["seq"])] - 1.0:
            continue
        if s["t"] - times[i] > PLAN_MAX_AGE_S:
            continue
        pts = plans[i][1]
        if not pts or math.dist(pts[-1], tuple(s["end"])) > PLAN_OFF_M:
            continue
        s["plan_m"] = plan_left(pts, (s["x"], s["y"]))
        used += s["plan_m"] is not None
    return used


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="append", required=True, metavar="NAME=FILE")
    ap.add_argument("--bag", action="append", default=[], metavar="NAME:ROBOT=FILE")
    ap.add_argument("--json", type=Path, required=True)
    args = ap.parse_args()
    bags = {}
    for item in args.bag:
        key, f = item.split("=", 1)
        name, robot = key.split(":")
        bags.setdefault(name, []).append((robot, f))
    out = {"runs": {}, "samples": []}
    for pair in args.record:
        name, f = pair.split("=", 1)
        samples, ends, poses, _ = legs_from_record(f, name)
        recv = {r: Track(v) for r, v in poses.items() if v}
        info = {}
        for robot, bag in bags.get(name, ()):
            amcl, plans = read_bag(bag, robot)
            off, gap = clock_offset(amcl, recv[robot])
            info[robot] = {"plans": len(plans), "clock_offset_s": off, "amcl_vs_received_m": gap}
            if off is not None:
                info[robot]["nav_samples_with_plan"] = add_plans(samples, plans, off, robot)
        done = finish(samples, ends, recv)
        info["samples"] = len(done)
        info["legs"] = len({(s["robot"], s["order_id"], s["seq"]) for s in done})
        out["runs"][name] = info
        out["samples"] += done
        print(name, info, flush=True)
    args.json.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
