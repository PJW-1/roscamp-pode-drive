"""cleaner FollowWall Gazebo 두 판 판정 숫자. python3 analyze.py <결과 루트>"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(sys.argv[1])
OUT = ROOT / "summary"
OUT.mkdir(exist_ok=True)

from fleet_core.coverage import FOOTPRINT, body_half_width  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402

site = load_fleet_map("v7")
X0, Y0, X1, Y1 = site.bounds()
HALF = body_half_width()
O_IN = site.node_pose("O_IN")[:2]


def events(mode):
    with open(ROOT / mode / "events.csv", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def body_gap(x, y, yaw):
    """몸 발자국과 HALL 바깥 사각형 벽 사이 최소 틈(m)과 가장 가까운 벽 이름."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]
    best = (1e9, "")
    for name, d in (("S", min(p[1] - Y0 for p in pts)), ("N", min(Y1 - p[1] for p in pts)),
                    ("W", min(p[0] - X0 for p in pts)), ("E", min(X1 - p[0] for p in pts))):
        if d < best[0]:
            best = (d, name)
    return best


def centre_wall(x, y):
    return min(y - Y0, Y1 - y, x - X0, X1 - x)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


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


def pct(a, qs=(0, 5, 25, 50, 75, 95, 100)):
    a = np.asarray(a, dtype=float)
    if a.size == 0:
        return {}
    return {f"p{q}": round(float(np.percentile(a, q)), 4) for q in qs}


res = {"bounds": [X0, Y0, X1, Y1], "half_width": HALF, "O_IN": O_IN}

# ---- 6, 7, 8: fleet_record.jsonl 두 판(events.csv는 판이 상한에 걸려 생기지 않았다) ----
def record(mode):
    out = []
    with open(ROOT / mode / "fleet_record.jsonl", encoding="utf-8") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


for mode in ("on", "off"):
    rec = record(mode)
    ev = [r for r in rec if r.get("out") == "EventOut"]
    ship = [(r["t"], r["order_id"], r["robot"]) for r in rec
            if r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED"]
    codes = {}
    for r in ev:
        codes[r["code"]] = codes.get(r["code"], 0) + 1
    res[mode] = {"orders_shipped": len(ship), "ships": ship,
                 "last_ship_s": max(t for t, _, _ in ship) if ship else None,
                 "codes": codes, "record_last_t": max(r.get("t", 0) for r in rec[1:]),
                 "edge_events": [(r["t"], r["code"], r["detail"][:100]) for r in ev
                                 if r["code"].startswith("CLEAN") and ("edge" in r["detail"] or "EDGE" in r["code"])],
                 "clean_stuck": [(r["t"], r["detail"]) for r in ev if r["code"] == "CLEAN_STUCK"],
                 "warn_error": [(r["t"], r["level"], r["code"], r.get("robot"), r["detail"][:100]) for r in ev
                                if r["level"] in ("WARN", "ERROR")]}
    fc = ROOT / mode / "fleet_check.json"
    if fc.exists():
        res[mode]["fleet_check"] = json.loads(fc.read_text())
    # O_IN 근처(0.15 m 안)에서 10 s 넘게 서 있던 구간(관제가 받은 로봇 상태)
    by = {}
    for r in rec:
        if r.get("in") == "on_robot_state":
            a = r["args"]
            by.setdefault(a[0], []).append((r["t"], a[1], a[2], a[4]))
    stops = []
    for robot, seq in by.items():
        start = None
        for (t, x, y, st), nxt in zip(seq, seq[1:] + [None]):
            near = math.hypot(x - O_IN[0], y - O_IN[1]) < 0.15
            still = nxt is not None and math.hypot(nxt[1] - x, nxt[2] - y) < 0.005
            if near and still:
                start = t if start is None else start
            else:
                if start is not None and t - start > 10:
                    stops.append((robot, round(start, 1), round(t - start, 1), st))
                start = None
    res[mode]["o_in_stops_over_10s"] = stops
    # 줄·가장자리 다리 시간(CLEAN_SENT -> DONE)
    sent, durs = {}, {}
    for r in ev:
        if r["code"] == "CLEAN_SENT":
            sent[r["detail"].split(" to ")[0]] = r["t"]
        if r["code"] in ("CLEAN_LINE_DONE", "CLEAN_EDGE_LEG_DONE"):
            key = " ".join(r["detail"].split(" ")[:2])
            if key in sent:
                durs.setdefault(key, []).append(round(r["t"] - sent.pop(key), 1))
    res[mode]["leg_durations"] = durs

# ---- 2~5: 켠 판 bag ----
topics = ["/pode2/amcl_pose", "/pode3/FollowWall/state", "/pode3/cmd_vel", "/pode3/sim/truth", "/central/events",
          "/pode3/amcl_pose", "/pode3/is_rotating_to_heading"]
bag = read_bag(ROOT / "on" / "bag", topics)
res["bag_counts"] = {t: len(v) for t, v in bag.items()}
res["bag_span"] = [min(t for v in bag.values() for t, _ in v), max(t for v in bag.values() for t, _ in v)]
res["pode2_amcl_times"] = [round(t - res["bag_span"][0], 1) for t, _ in bag["/pode2/amcl_pose"]][:20]

# 다리 구간: CLEAN_SENT부터 다음 CLEAN_ 사건까지(bag 받은 시각)
ev = [(t, m) for t, m in bag["/central/events"] if m.source == "pode3" or m.code.startswith("CLEAN")]
legs = []
for i, (t, m) in enumerate(ev):
    if m.code != "CLEAN_SENT":
        continue
    end = next(((t2, m2) for t2, m2 in ev[i + 1:] if m2.code.startswith("CLEAN")
                and m2.code not in ("CLEAN_LINE_DEFERRED",)), (t + 600, None))
    kind = m.detail.split(" ")[0]
    legs.append({"kind": kind, "detail": m.detail, "t0": t, "t1": end[0],
                 "end": end[1].code if end[1] else None})
res["legs"] = [{**leg, "dur": round(leg["t1"] - leg["t0"], 1)} for leg in legs]


def within(seq, t0, t1):
    return [(t, m) for t, m in seq if t0 <= t <= t1]


truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
         for t, m in bag["/pode3/sim/truth"]]
# truth와 amcl의 차이(틀이 같은지)
tt = np.array([a[0] for a in truth])
diffs = []
for t, m in bag["/pode3/amcl_pose"]:
    k = int(np.searchsorted(tt, t))
    if 0 < k < len(truth):
        diffs.append(math.hypot(truth[k][1] - m.pose.pose.position.x, truth[k][2] - m.pose.pose.position.y))
res["truth_vs_amcl_m"] = pct(diffs)

# 전체 판 몸-벽 최소 틈
allgap = [body_gap(x, y, yaw)[0] for _, x, y, yaw in truth]
res["run_min_body_gap_m"] = round(min(allgap), 4) if allgap else None

per_leg = []
for leg in legs:
    fw = within(bag["/pode3/FollowWall/state"], leg["t0"], leg["t1"])
    tr = [a for a in truth if leg["t0"] <= a[0] <= leg["t1"]]
    cv = within(bag["/pode3/cmd_vel"], leg["t0"], leg["t1"])
    rot = within(bag["/pode3/is_rotating_to_heading"], leg["t0"], leg["t1"])
    row = {"kind": leg["kind"], "detail": leg["detail"][:60], "dur_s": round(leg["t1"] - leg["t0"], 1),
           "end": leg["end"], "fw_msgs": len(fw)}
    if fw:
        seen = [m for _, m in fw if m.wall_seen]
        row["wall_seen_frac"] = round(len(seen) / len(fw), 3)
        row["error_mm"] = pct([m.error * 1000 for m in seen])
        row["shift_mm"] = pct([m.applied_shift * 1000 for _, m in fw])
        row["shift_nonzero_frac"] = round(sum(1 for _, m in fw if abs(m.applied_shift) > 1e-6) / len(fw), 3)
        row["lidar_gap_mm"] = pct([(m.measured_dist - HALF) * 1000 for m in seen])
    if tr:
        g = [body_gap(x, y, yaw) for _, x, y, yaw in tr]
        # 벽을 따라가는 부분: 몸 중심이 벽에서 0.12 m 안이고 벽과 나란(15도 안)
        follow = []
        for (_, x, y, yaw), (gap, wall) in zip(tr, g):
            along = yaw if wall in ("S", "N") else yaw - math.pi / 2
            par = abs(math.sin(along)) < math.sin(math.radians(15))
            if centre_wall(x, y) < 0.12 and par:
                follow.append(gap)
        row["truth_gap_follow_mm"] = pct([v * 1000 for v in follow])
        row["truth_gap_follow_n"] = len(follow)
        row["truth_gap_follow_in_2_4cm"] = (round(sum(1 for v in follow if 0.02 <= v <= 0.04) / len(follow), 3)
                                            if follow else None)
        row["truth_min_gap_mm"] = round(min(v for v, _ in g) * 1000, 1)
        row["truth_min_centre_wall_m"] = round(min(centre_wall(x, y) for _, x, y, _ in tr), 3)
    if cv:
        v = np.array([m.linear.x for _, m in cv])
        w = np.array([m.angular.z for _, m in cv])
        spin = (np.abs(v) < 0.01) & (np.abs(w) > 0.3)
        big = w[np.abs(w) > 0.2]
        flips = int(np.sum(np.diff(np.sign(big)) != 0)) if big.size > 1 else 0
        dt = np.diff([t for t, _ in cv]).mean() if len(cv) > 1 else 0
        row.update(cmd_n=len(cv), spin_s=round(float(spin.sum() * dt), 2), w_flips=flips,
                   v_min=round(float(v.min()), 3), v_max=round(float(v.max()), 3),
                   back_frac=round(float((v < -0.005).mean()), 3),
                   w_absmax=round(float(np.abs(w).max()), 3))
    if rot:
        row["rotating_true"] = sum(1 for _, m in rot if m.data)
    per_leg.append(row)
res["per_leg"] = per_leg

(OUT / "analysis.json").write_text(json.dumps(res, indent=1, ensure_ascii=False, default=str), encoding="utf-8")
print(json.dumps({k: res[k] for k in ("bounds", "half_width", "bag_counts", "truth_vs_amcl_m",
                                      "run_min_body_gap_m")}, default=str))
for mode in ("on", "off"):
    r = res[mode]
    print(mode, "shipped", r["orders_shipped"], "last", r["last_ship_s"], "stuck", len(r["clean_stuck"]),
          "o_in", r["o_in_stops_over_10s"])
    print(" codes", {k: v for k, v in r["codes"].items() if k.startswith("CLEAN")})
    print(" durs", r["leg_durations"])
for row in per_leg:
    print(json.dumps(row, ensure_ascii=False))
