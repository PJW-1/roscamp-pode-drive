"""12-01 2단계 Gazebo 판 판정 숫자(보고서 11.2절 기준). python3 analyze.py <판 폴더>...

판 폴더마다 bag(mcap), run_meta.txt, mem.txt를 읽어 한 줄 JSON을 내고, 끝에 기준별 합을 낸다.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
from fleet_core.coverage import FOOTPRINT
from fleet_core.fleet_map import load_fleet_map

site = load_fleet_map("v7")
X0, Y0, X1, Y1 = site.bounds()
SHELVES = [tuple(r) for r in site.sim_shelves] if getattr(site, "sim_shelves", None) else []
ROBOTS = ("pode1", "pode2", "pode3")


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def body_pts(x, y, yaw, step=0.005):
    """몸 발자국 둘레를 step 간격으로."""
    c, s = math.cos(yaw), math.sin(yaw)
    poly = [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return out


def wall_gap(x, y, yaw):
    """몸 발자국과 바깥 벽 최소 틈(m)과 벽 이름."""
    pts = body_pts(x, y, yaw)
    gaps = {"S": min(p[1] - Y0 for p in pts), "N": min(Y1 - p[1] for p in pts),
            "W": min(p[0] - X0 for p in pts), "E": min(X1 - p[0] for p in pts)}
    name = min(gaps, key=gaps.get)
    return gaps[name], name


def rect_gap(pts, r):
    """점들과 사각형 [x0, y0, x1, y1]의 최소 거리(안이면 음수)."""
    x0, y0, x1, y1 = r
    best = math.inf
    for px, py in pts:
        dx = max(x0 - px, 0.0, px - x1)
        dy = max(y0 - py, 0.0, py - y1)
        d = math.hypot(dx, dy) if (dx or dy) else -min(px - x0, x1 - px, py - y0, y1 - py)
        best = min(best, d)
    return best


def centre_wall(x, y):
    return min(y - Y0, Y1 - y, x - X0, X1 - x)


def within(seq, t0, t1):
    return [(t, m) for t, m in seq if t0 <= t <= t1]


def spin_time(cv):
    """|v| < 0.01이고 |w| > 0.01인 cmd_vel 시간(다음 메시지까지, 한 간격 0.2 s 상한)."""
    total = 0.0
    for (t, m), (t2, _) in zip(cv, cv[1:]):
        if abs(m.linear.x) < 0.01 and abs(m.angular.z) > 0.01:
            total += min(t2 - t, 0.2)
    return total


def analyze(run: Path) -> dict:
    meta = (run / "run_meta.txt").read_text(encoding="utf-8") if (run / "run_meta.txt").exists() else ""
    res = {"run": run.name, "mode": "on" if run.name.endswith("on") else "off", "meta": meta.strip()}
    summ = run / "summary.json"
    if summ.exists():
        s = json.loads(summ.read_text(encoding="utf-8"))
        res["monitor"] = {k: s.get(k) for k in ("pass", "timed_out", "orders_shipped", "orders_total")}
    mem = run / "mem.txt"
    if mem.exists():
        rows = [ln.split() for ln in mem.read_text().splitlines() if ln and ln[0].isdigit()]
        res["mem_available_min_mb"] = min(int(r[1]) for r in rows) if rows else None
        res["gz_rss_max_mb"] = max(int(r[2]) for r in rows) if rows else None
    res["memstop"] = (run / "MEMSTOP").exists()
    topics = ["/central/events", "/pode3/FollowWall/state", "/pode3/cmd_vel", "/pode3/sim/truth",
              *[f"/{r}/state" for r in ROBOTS]]
    bag = read_bag(run / "bag", topics)
    res["bag_counts"] = {t: len(v) for t, v in bag.items()}
    ev = bag["/central/events"]
    codes = {}
    for _, m in ev:
        codes[m.code] = codes.get(m.code, 0) + 1
    res["clean_stuck"] = codes.get("CLEAN_STUCK", 0)
    res["shipped"] = codes.get("ORDER_SHIPPED", 0)
    res["laps_done"] = codes.get("CLEAN_LAP_DONE", 0)
    res["clean_stuck_detail"] = [m.detail[:90] for _, m in ev if m.code == "CLEAN_STUCK"]
    # LOCALIZING이 30 s 넘게 이어진 로봇
    loc = {}
    for r in ROBOTS:
        seq = bag[f"/{r}/state"]
        start, longest = None, 0.0
        for t, m in seq:
            if m.state == "LOCALIZING":
                start = t if start is None else start
                longest = max(longest, t - start)
            else:
                start = None
        if longest > 30:
            loc[r] = round(longest, 1)
    res["localizing_over_30s"] = loc

    truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
             for t, m in bag["/pode3/sim/truth"]]
    # 5: 접촉(바깥 벽, 진열대), 1/4 표본으로 충분(약 7 Hz)
    wmin, smin = math.inf, math.inf
    for _, x, y, yaw in truth[::4]:
        wmin = min(wmin, wall_gap(x, y, yaw)[0])
        pts = body_pts(x, y, yaw)
        for r in SHELVES:
            smin = min(smin, rect_gap(pts, r))
    res["min_gap_outer_wall_mm"] = round(wmin * 1000, 1) if truth else None
    res["min_gap_shelf_mm"] = round(smin * 1000, 1) if truth and SHELVES else None

    clean = [(t, m) for t, m in ev if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code != "CLEAN_LINE_DEFERRED"), t + 600)
        legs.append((m.detail.split(" ")[0], " ".join(m.detail.split(" ")[:2]), t, end))
    edge_rows, line_far_n, line_far_nz, follow = [], 0, 0, []
    tt = np.array([a[0] for a in truth])
    for kind, name, a, b in legs:
        if kind == "line":
            for t, m in within(bag["/pode3/FollowWall/state"], a, b):
                k = int(np.searchsorted(tt, t)) - 1
                if k < 0:
                    continue
                if centre_wall(truth[k][1], truth[k][2]) > 0.2:
                    line_far_n += 1
                    line_far_nz += abs(m.applied_shift) > 1e-6
        elif kind == "edge":
            tr = [p for p in truth if a <= p[0] <= b]
            for _, x, y, yaw in tr:
                gap, wall = wall_gap(x, y, yaw)
                along = yaw if wall in ("S", "N") else yaw - math.pi / 2
                if centre_wall(x, y) < 0.12 and abs(math.sin(along)) < math.sin(math.radians(15)):
                    follow.append(gap)
            edge_rows.append({"leg": name, "dur_s": round(b - a, 1),
                              "spin_s": round(spin_time(within(bag["/pode3/cmd_vel"], a, b)), 2)})
    res["edge_legs"] = edge_rows
    res["edge_spin_max_s"] = max((r["spin_s"] for r in edge_rows), default=None)
    res["edge_follow_n"] = len(follow)
    res["edge_follow_in_2_4cm"] = (round(sum(0.02 <= g <= 0.04 for g in follow) / len(follow), 3)
                                   if follow else None)
    res["edge_follow_gap_mm_p0_50_100"] = ([round(float(np.percentile(follow, q)) * 1000, 1)
                                           for q in (0, 50, 100)] if follow else None)
    res["line_far_samples"] = line_far_n
    res["line_far_shift_nonzero_frac"] = round(line_far_nz / line_far_n, 4) if line_far_n else None
    return res


if __name__ == "__main__":
    runs = [analyze(Path(p)) for p in sys.argv[1:]]
    for r in runs:
        print(json.dumps(r, ensure_ascii=False))
