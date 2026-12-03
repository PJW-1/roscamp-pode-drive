"""Gazebo 전 · 후 판 판정 숫자(기준 문서 3절). python3 analyze_gz.py <판 폴더 루트> [몇 s까지 셀지, 기본 245]

출고 수, CLEAN_STUCK, O_IN 0.15 m 안에서 10 s 넘게 선 구간(관제가 받은 로봇 상태, 11-30과 같은 정의),
로봇 사이 중심 거리(fleet_check.json), 참 자세(bag의 sim/truth)와 Nav2 발자국으로 잰 로봇 사이 · 벽 · 진열대 최소 틈
(0 이하면 접촉), 청소 사건 수를 판마다 한 줄로 낸다. ROS 환경을 source하고 돌린다.
"""
import json
import math
import sys
from pathlib import Path

from fleet_core.coverage import FOOTPRINT
from fleet_core.fleet_map import load_fleet_map

SITE = load_fleet_map("v7")
O_IN = SITE.node_pose("O_IN")[:2]
ROBOTS = ("pode1", "pode2", "pode3")


def truth(bag):
    """bag의 /<로봇>/sim/truth(참 자세)를 로봇마다 (시뮬 시각 s, x, y, yaw) 목록으로."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    topics = {f"/{n}/sim/truth": n for n in ROBOTS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = {n: [] for n in ROBOTS}
    while reader.has_next():
        topic, data, t = reader.read_next()
        m = deserialize_message(data, Odometry)
        q, pos = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = m.header.stamp
        out[topics[topic]].append((stamp.sec + stamp.nanosec * 1e-9, pos.x, pos.y, yaw))
    return out


def body(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]


def seg_gap(a, b, c, d):
    """선분 ab와 cd 사이 최소 거리(만나면 0)."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def point(p, q, r):
        dx, dy = q[0] - p[0], q[1] - p[1]
        k = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((r[0] - p[0]) * dx + (r[1] - p[1]) * dy)
                                                   / (dx * dx + dy * dy)))
        return math.hypot(r[0] - p[0] - k * dx, r[1] - p[1] - k * dy)

    if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
        return 0.0
    return min(point(a, b, c), point(a, b, d), point(c, d, a), point(c, d, b))


def poly_gap(p, q):
    return min(seg_gap(p[i], p[(i + 1) % len(p)], q[j], q[(j + 1) % len(q)])
               for i in range(len(p)) for j in range(len(q)))


def rect(r):
    return [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]


def gaps(tr):
    """몸 발자국(Nav2 footprint) 기준 최소 틈(m): 로봇 사이, 벽(HALL 바깥 사각형), 진열대 · 칸막이(site.shelves)."""
    x0, y0, x1, y1 = SITE.bounds()
    shelves = [rect(r) for r in SITE.shelves]
    best = {"robots": (math.inf, None, None), "wall": (math.inf, None, None),
            "shelf": (math.inf, None, None)}
    idx = {n: 0 for n in ROBOTS}
    for t, x, y, yaw in tr["pode1"][::2]:
        poses = {"pode1": (x, y, yaw)}
        for n in ROBOTS[1:]:
            seq = tr[n]
            while idx[n] + 1 < len(seq) and seq[idx[n] + 1][0] <= t:
                idx[n] += 1
            if seq:
                poses[n] = seq[idx[n]][1:]
        polys = {n: body(*p) for n, p in poses.items()}
        names = list(polys)
        for i, a in enumerate(names):
            pa = polys[a]
            wall = min(min(px - x0, x1 - px, py - y0, y1 - py) for px, py in pa)
            if wall < best["wall"][0]:
                best["wall"] = (wall, round(t, 2), a)
            ax, ay = poses[a][:2]
            for sh, r in zip(shelves, SITE.shelves):
                if r[0] - 0.15 <= ax <= r[2] + 0.15 and r[1] - 0.15 <= ay <= r[3] + 0.15:
                    g = poly_gap(pa, sh)
                    if g < best["shelf"][0]:
                        best["shelf"] = (g, round(t, 2), a)
            for b in names[i + 1:]:
                if math.dist(poses[a][:2], poses[b][:2]) < 0.30:
                    g = poly_gap(pa, polys[b])
                    if g < best["robots"][0]:
                        best["robots"] = (g, round(t, 2), f"{a}-{b}")
    return {k: {"gap_m": None if v[0] == math.inf else round(v[0], 4), "t": v[1], "who": v[2]}
            for k, v in best.items()}


def record(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def o_in_stops(rec, near_m=0.15):
    """O_IN에서 near_m 안에 10 s 넘게 선 구간(관제가 받은 로봇 상태): (로봇, 시작 s, 길이 s, 상태, O_IN까지 거리 m)."""
    by = {}
    for r in rec:
        if r.get("in") == "on_robot_state":
            a = r["args"]
            by.setdefault(a[0], []).append((r["t"], a[1], a[2], a[4]))
    stops = []
    for robot, seq in by.items():
        start = None
        for (t, x, y, st), nxt in zip(seq, seq[1:] + [None]):
            gap = math.hypot(x - O_IN[0], y - O_IN[1])
            still = nxt is not None and math.hypot(nxt[1] - x, nxt[2] - y) < 0.005
            if gap < near_m and still:
                start = (t, gap) if start is None else start
            else:
                if start is not None and t - start[0] > 10:
                    stops.append((robot, round(start[0], 1), round(t - start[0], 1), st, round(start[1], 3)))
                start = None
    return stops


def point_seg(r, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    k = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((r[0] - a[0]) * dx + (r[1] - a[1]) * dy)
                                               / (dx * dx + dy * dy)))
    return math.hypot(r[0] - a[0] - k * dx, r[1] - a[1] - k * dy)


def h4(rec, cleaners):
    """H4 표시: 운반 로봇의 nav_goal 다리마다, 관제가 보는 띠 중심선(그때 자리 -> 끝 지점 곧은 선)에서
    실제로 그 뒤에 지나간 자리(관제가 받은 위치)가 가장 멀리 벗어난 거리(m)."""
    order_of, segs, done, pos = {}, {}, {}, {}
    for r in rec:
        if r.get("out") == "MoveOrderCmd" and r["robot"] not in cleaners:
            order_of[(r["robot"], r["goal_id"])] = r["order_id"]
            for seg in r["base"]:
                if seg["mode"] == "nav_goal":
                    segs[(r["robot"], r["order_id"], seg["seq_id"])] = (seg["end_node"], (seg["x"], seg["y"]))
        elif r.get("in") == "on_move_feedback":
            a = r["args"]
            order = order_of.get((a[0], a[1]))
            if order is not None:
                done.setdefault((a[0], order), []).append((r["t"], a[2]))
        elif r.get("in") == "on_robot_state":
            a = r["args"]
            pos.setdefault(a[0], []).append((r["t"], a[1], a[2]))
    out = []
    for (robot, order, seq), (node, end) in sorted(segs.items()):
        times = [t for t, last in done.get((robot, order), []) if last == seq - 1]
        if len(times) < 2:
            continue
        pts = [(x, y) for t, x, y in pos.get(robot, []) if times[0] <= t <= times[-1]]
        worst = max((point_seg(q, pts[i], end) for i in range(len(pts)) for q in pts[i + 1:]),
                    default=0.0)
        out.append({"robot": robot, "end_node": node, "t0": round(times[0], 1),
                    "t1": round(times[-1], 1), "max_off_m": round(worst, 3)})
    return out


NEAR_GAP_M = 0.02  # 이 틈 아래로 붙은 구간을 만남으로 적는다. 틈 0은 발자국이 겹침(접촉)


def meetings(tr):
    """로봇 둘의 발자국 틈이 NEAR_GAP_M 아래인 구간들: 쌍, 시작 · 끝(시뮬 s), 최소 틈, 그때 중심 거리와 자리.

    touch_s는 그 구간 안에서 발자국 변이 실제로 엇갈린(틈이 정확히 0인) 표본이 바로 이어진 시간의 합,
    touch_t0는 처음 엇갈린 시각이다. 틈과 시각 모두 반올림하기 전의 값으로 세고, 적을 때만 반올림한다.
    """
    out = []
    for i, a in enumerate(ROBOTS):
        for b in ROBOTS[i + 1:]:
            seq, j, cur, last = tr[b], 0, None, (0.0, math.inf)
            if not seq:
                continue
            for t, x, y, yaw in tr[a]:
                while j + 1 < len(seq) and seq[j + 1][0] <= t:
                    j += 1
                d = math.dist((x, y), seq[j][1:3])
                g = poly_gap(body(x, y, yaw), body(*seq[j][1:])) if d < 0.30 else math.inf
                before, last = last, (t, g)
                if g > NEAR_GAP_M:
                    continue
                if cur is not None and t - cur["end"] < 1.0:
                    if g <= 0.0 and before[1] <= 0.0:
                        cur["touch_s"] += t - before[0]
                    cur["end"] = t
                    if g < cur["raw"]:
                        cur.update(raw=g, centre_m=round(d, 3))
                else:
                    cur = {"pair": f"{a}-{b}", "start": t, "end": t, "raw": g, "centre_m": round(d, 3),
                           "touch_s": 0.0, "touch_t0": None, "touch_n": 0,
                           a: (round(x, 2), round(y, 2)), b: tuple(round(v, 2) for v in seq[j][1:3])}
                    out.append(cur)
                if g <= 0.0:
                    cur["touch_n"] += 1
                    cur["touch_t0"] = t if cur["touch_t0"] is None else cur["touch_t0"]
    for m in out:
        m.update(t0=round(m.pop("start"), 2), t1=round(m.pop("end"), 2), gap_m=round(m.pop("raw"), 4),
                 touch_s=round(m["touch_s"], 2),
                 touch_t0=None if m["touch_t0"] is None else round(m["touch_t0"], 3))
    return out


def analyze(run):
    rec = record(run / "fleet_record.jsonl")
    ev = [r for r in rec if r.get("out") == "EventOut"]
    ship = [(r["t"], r["order_id"]) for r in rec
            if r.get("out") == "ReportOrderCmd" and r.get("status") == "SHIPPED"]
    codes = {}
    for r in ev:
        codes[r["code"]] = codes.get(r["code"], 0) + 1
    check, verdict = run / "fleet_check.json", run / "summary.json"
    tr = truth(run / "bag") if (run / "bag").exists() else None
    return {"run": run.name, "meta": (run / "run_meta.txt").read_text(encoding="utf-8").splitlines(),
            "scenario_pass": json.loads(verdict.read_text())["pass"] if verdict.exists() else None,
            "record_last_t": round(max(r.get("t", 0) for r in rec[1:]), 1),
            "orders_shipped": len(ship), "ships": [(round(t, 1), o) for t, o in ship],
            "last_ship_s": round(max(t for t, _ in ship), 1) if ship else None,
            "clean_stuck": [(round(r["t"], 1), r["detail"]) for r in ev if r["code"] == "CLEAN_STUCK"],
            "clean_home": [(round(r["t"], 1), r["detail"][:90]) for r in ev if r["code"] == "CLEAN_HOME"],
            "o_in_stops_over_10s": o_in_stops(rec),
            "o_in_stops_over_10s_within_0.20": o_in_stops(rec, 0.20),
            "clean_codes": {k: v for k, v in sorted(codes.items()) if k.startswith("CLEAN")},
            "warn_error": [(round(r["t"], 1), r.get("robot"), r["code"]) for r in ev
                           if r["level"] in ("WARN", "ERROR")],
            "truth_gaps": gaps(tr) if tr else None,
            "meetings": meetings(tr) if tr else None,
            "h4_nav_goal_off": h4(rec, set(rec[0].get("cleaners", []))),
            "fleet_check": {k: v for k, v in json.loads(check.read_text()).items() if k != "robots"}
            if check.exists() else None}


def cell(row, until):
    """표 한 줄. 판 길이가 달라서 until(시뮬 s)까지의 수를 내고, 판 전체의 수를 괄호에 적는다."""
    def n(times, need_s=0.0):
        times = list(times)
        return f"{sum(t + need_s < until for t in times)} ({len(times)})"

    g, h, meet = row["truth_gaps"], row["h4_nav_goal_off"], row["meetings"] or []
    touch = [m for m in meet if m["touch_n"]]
    near = min((m["gap_m"] for m in meet if m["t0"] <= until), default=None)
    check = row["fleet_check"] or {}
    return (f"| {row['run']} | {n(t for t, _ in row['ships'])} | {row['record_last_t']} "
            f"| {n(t for t, _ in row['clean_stuck'])} "
            f"| {n((t for _, t, _, _, _ in row['o_in_stops_over_10s']), 10.0)} "
            f"| {n((t for _, t, _, _, _ in row['o_in_stops_over_10s_within_0.20']), 10.0)} "
            f"| {n(m['touch_t0'] for m in touch)} "
            f"| {'-' if near is None else near} "
            f"| {g['robots']['gap_m']} · {g['wall']['gap_m']} · {g['shelf']['gap_m']} "
            f"| {check.get('real_time_factor')} "
            f"| {n(t for t, _, _ in row['warn_error'])} "
            f"| {len(h)}개, 최대 {max((x['max_off_m'] for x in h), default=0)} m, 0.235 m 넘음 "
            f"{sum(x['max_off_m'] > 0.235 for x in h)} |")


def main(root, until):
    rows = []
    for run in sorted((p for p in root.iterdir() if p.is_dir() and (p / "fleet_record.jsonl").exists()),
                      key=lambda p: int(p.name.split("_")[0])):
        rows.append(analyze(run))
        print(json.dumps(rows[-1], ensure_ascii=False))
    (root / "summary.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    table = [f"| 판 | 출고 {until:.0f} s까지 (전체) | 기록 끝 s | CLEAN_STUCK | O_IN 0.15 m 안에서 10 s 넘게 섬 | 같은 것을 0.20 m로 "
             f"| 접촉(발자국 겹침) 구간 | {until:.0f} s까지 로봇 사이 2 cm 아래 최소 틈 m "
             "| 판 전체 최소 틈 m: 로봇 사이 · 벽 · 진열대 | 실시간 비율 | WARN · ERROR 사건 "
             "| H4: 운반 nav_goal 다리가 곧은 선에서 벗어난 거리 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    table += [cell(r, until) for r in rows]
    (root / "table.md").write_text("\n".join(table) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main(Path(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 245.0)
