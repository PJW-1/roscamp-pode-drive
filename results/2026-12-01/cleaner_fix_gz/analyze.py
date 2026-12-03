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
# 다리 끝: 다음 다리를 보냈거나, 줄·가장자리 다리·바퀴가 끝남(양보 같은 중간 사건은 다리를 끊지 않는다)
LEG_ENDS = {"CLEAN_SENT", "CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE", "CLEAN_EDGE_DONE", "CLEAN_LAP_DONE"}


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


def body_pts(x, y, yaw, step=0.001):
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
    """점들(N x 2)과 사각형 [x0, y0, x1, y1]의 최소 거리(점이 안이면 0 이하)."""
    x0, y0, x1, y1 = r
    dx = np.maximum(np.maximum(x0 - pts[:, 0], 0.0), pts[:, 0] - x1)
    dy = np.maximum(np.maximum(y0 - pts[:, 1], 0.0), pts[:, 1] - y1)
    inside = -np.minimum.reduce([pts[:, 0] - x0, x1 - pts[:, 0], pts[:, 1] - y0, y1 - pts[:, 1]])
    d = np.where((dx > 0) | (dy > 0), np.hypot(dx, dy), inside)
    return float(d.min())


def corner_inside(poly, r):
    """사각형 꼭짓점이 몸 다각형 안에 있으면 참(둘레 점 사이로 파고든 접촉)."""
    x0, y0, x1, y1 = r
    for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
        inside = False
        for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
            if (ay > cy) != (by > cy) and cx < ax + (cy - ay) * (bx - ax) / (by - ay):
                inside = not inside
        if inside:
            return True
    return False


def centre_wall(x, y):
    return min(y - Y0, Y1 - y, x - X0, X1 - x)


def within(seq, t0, t1):
    return [(t, m) for t, m in seq if t0 <= t <= t1]


def spin_time(cv, t_end):
    """|v| < 0.01이고 |w| > 0.01인 cmd_vel 시간: 그 명령은 다음 메시지(마지막은 다리 끝)까지 이어진다고 본다."""
    total = 0.0
    # 마지막 명령은 다리 끝까지, 다만 0.5 s(제어 주기 20 Hz의 10배)까지만 본다(기록 끝 뒤를 세지 않게)
    last = [min(t_end, cv[-1][0] + 0.5)] if cv else []
    for (t, m), t2 in zip(cv, [t for t, _ in cv[1:]] + last):
        if abs(m.linear.x) < 0.01 and abs(m.angular.z) > 0.01:
            total += t2 - t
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
    # 1, 6: 관제 기록(fleet_record.jsonl)의 사건과 출고 보고
    rec = []
    with open(run / "fleet_record.jsonl", encoding="utf-8") as f:
        for line in f:
            try:
                rec.append(json.loads(line))
            except ValueError:
                pass
    out_ev = [r for r in rec if r.get("out") == "EventOut"]
    res["clean_stuck"] = sum(r["code"] == "CLEAN_STUCK" for r in out_ev)
    res["clean_stuck_detail"] = [r["detail"][:90] for r in out_ev if r["code"] == "CLEAN_STUCK"]
    res["laps_done"] = sum(r["code"] == "CLEAN_LAP_DONE" for r in out_ev)
    res["shipped"] = len({r.get("order_id") for r in rec
                          if r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED"})
    res["bag_shipped_events"] = sum(m.code == "ORDER_SHIPPED" for _, m in ev)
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
    # 5: 접촉(바깥 벽, 진열대): 참 자세 표본 모두, 둘레 1 mm 간격, 진열대 꼭짓점이 몸 안인지도
    wmin, smin = math.inf, math.inf
    for _, x, y, yaw in truth:
        pts = np.array(body_pts(x, y, yaw))
        wmin = min(wmin, float(min((pts[:, 1] - Y0).min(), (Y1 - pts[:, 1]).min(),
                                   (pts[:, 0] - X0).min(), (X1 - pts[:, 0]).min())))
        c, s = math.cos(yaw), math.sin(yaw)
        poly = [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]
        for r in SHELVES:
            if math.dist((x, y), ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)) > 0.6:
                continue  # 멀리 있는 진열대(가장 긴 것의 반 길이 0.46 m + 몸 0.08 m 밖)는 건너뛴다
            smin = min(smin, rect_gap(pts, r))
            if corner_inside(poly, r):
                smin = min(smin, 0.0)
    res["min_gap_outer_wall_mm"] = round(wmin * 1000, 1) if truth else None
    res["min_gap_shelf_mm"] = round(smin * 1000, 1) if truth and SHELVES else None

    clean = [(t, m) for t, m in ev if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code != "CLEAN_SENT":
            continue
        end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in LEG_ENDS), t + 600)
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
                              "spin_s": round(spin_time(within(bag["/pode3/cmd_vel"], a, b), b), 2)})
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
