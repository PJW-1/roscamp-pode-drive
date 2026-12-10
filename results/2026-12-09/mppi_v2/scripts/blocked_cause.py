"""V4s_hall 막힌 칸 원인 확인(기준 11.10절): keeper 막힘 판단마다 (가) · (나) · 둘 다 아님 · 모름.

  source /opt/ros/jazzy/setup.bash
  python3 blocked_cause.py --root ~/gz_runs/mppi_v2_2026-12-09/sim --cells D_hall_f D_hall_rpp --out DIR

판단마다 본다: 막힘 판단 앞뒤 2 s 전역 costmap의 막힌 점 칸 값, keeper가 본 costmap에서 그 칸 중심 0.07 m 안의
장애물 칸(100)과 카트 표면까지 거리, 그 칸이 처음 막힌 costmap 직전 1.5 s scan_filtered 점(TF로 옮긴 자리와
참값으로 옮긴 자리), 로봇 각속도(odom), 첫 계획 직전 costmap의 그 칸 값."""
import argparse
import bisect
import collections
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import keeper_start as ks  # noqa: E402

INSCRIBED_M = 0.07
ON_SURFACE_M = 0.02
SHIFT_M = 0.02
TURN_W = 0.3
WIN_S = 2.0
SCAN_BACK_S = 1.5
BLOCKED = 99
LETHAL = 100
NS = "/pode1/"
TOPICS = {"costmap": "global_costmap/costmap", "scan": "scan_filtered", "tf": "tf", "tf_static": "tf_static",
          "truth": "sim/truth", "odom": "odom", "decision": "plan_keep/decision"}
SCENE = "v4s_hall"


# ---- 2D 변환 ----
def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """a ∘ b (a 틀에서 본 b)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def apply(T, x, y):
    c, s = math.cos(T[2]), math.sin(T[2])
    return T[0] + c * x - s * y, T[1] + s * x + c * y


def lerp_pose(p, q, f):
    d = math.atan2(math.sin(q[2] - p[2]), math.cos(q[2] - p[2]))
    return (p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1]), p[2] + f * d)


def interp(ts, vals, t):
    """ts 정렬. 범위 밖이면 None(내다보지 않음)."""
    if not ts or t < ts[0] or t > ts[-1]:
        return None
    i = bisect.bisect_left(ts, t)
    if ts[i] == t or i == 0:
        return vals[i]
    f = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return lerp_pose(vals[i - 1], vals[i], f)


class TfBuffer:
    def __init__(self):
        self.static = {}
        self.dyn = collections.defaultdict(list)  # child → [(t, parent, T)]

    def add(self, parent, child, t, T, static=False):
        if static:
            self.static[child] = (parent, T)
        else:
            self.dyn[child].append((t, parent, T))

    def done(self):
        for k in self.dyn:
            self.dyn[k].sort(key=lambda e: e[0])
        self._ts = {k: [e[0] for e in v] for k, v in self.dyn.items()}

    def up(self, frame, t):
        """(parent, frame에서 parent로) 또는 None."""
        if frame in self.static:
            return self.static[frame]
        if frame in self.dyn:
            v = self.dyn[frame]
            T = interp(self._ts[frame], [e[2] for e in v], t)
            return None if T is None else (v[0][1], T)
        return None

    def lookup(self, target, frame, t):
        """target ← frame 변환(시각 t). 못 찾으면 None."""
        T, f = (0.0, 0.0, 0.0), frame
        for _ in range(16):
            if f == target:
                return T
            u = self.up(f, t)
            if u is None:
                return None
            f, T = u[0], compose(u[1], T)
        return None


# ---- 격자 ----
class Grid:
    def __init__(self, t, ox, oy, res, w, h, data):
        self.t, self.ox, self.oy, self.res, self.w, self.h, self.data = t, ox, oy, res, w, h, data

    def cell(self, x, y):
        mx, my = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        return (mx, my) if 0 <= mx < self.w and 0 <= my < self.h else None

    def value(self, x, y):
        c = self.cell(x, y)
        return None if c is None else self.data[c[1] * self.w + c[0]]

    def center(self, mx, my):
        return self.ox + (mx + 0.5) * self.res, self.oy + (my + 0.5) * self.res

    def lethal_near(self, x, y, r):
        """(x, y) 칸 중심에서 r 안의 장애물 칸 중심 [(cx, cy, 거리)]."""
        c = self.cell(x, y)
        if c is None:
            return []
        px, py = self.center(*c)
        k = int(math.ceil(r / self.res)) + 1
        out = []
        for my in range(max(0, c[1] - k), min(self.h, c[1] + k + 1)):
            for mx in range(max(0, c[0] - k), min(self.w, c[0] + k + 1)):
                if self.data[my * self.w + mx] >= LETHAL:
                    cx, cy = self.center(mx, my)
                    d = math.hypot(cx - px, cy - py)
                    if d <= r + 1e-9:
                        out.append((cx, cy, d))
        return out


def grid_before(grids, t):
    i = bisect.bisect_right([g.t for g in grids], t) - 1
    return grids[i] if i >= 0 else None


# ---- 판단 하나 나누기 ----
def classify(it):
    """it: first_plan_value, blockers [{d_surface}], needed_outside, outside_points [{shift, truth_d, w}]."""
    if it.get("first_plan_value") is None or not it.get("blockers"):
        return "모름"
    if it["first_plan_value"] >= BLOCKED:
        return "둘 다 아님"
    outside = [b for b in it["blockers"] if b["d_surface"] > ON_SURFACE_M]
    if not outside or not it["needed_outside"]:
        return "가"
    pts = it.get("outside_points") or []
    if not pts:
        return "모름"
    ok = [p for p in pts if p["shift"] > SHIFT_M and p["truth_d"] <= ON_SURFACE_M
          and p["w"] is not None and abs(p["w"]) >= TURN_W]
    return "나" if len(ok) * 2 > len(pts) else "둘 다 아님"


def conclude(labels):
    known = [x for x in labels if x != "모름"]
    if not labels:
        return "결론 없음(막힘 판단 0)"
    if not known:
        return "결론 없음(모두 모름)"
    lab, n = collections.Counter(known).most_common(1)[0]
    return lab if n * 3 > len(known) * 2 else "둘 다 아님(섞임)"


# ---- bag ----
def read_bag(bag):
    import rosbag2_py
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    types = {"costmap": OccupancyGrid, "scan": LaserScan, "tf": TFMessage, "tf_static": TFMessage,
             "truth": Odometry, "odom": Odometry, "decision": String}
    name = {NS + v: k for k, v in TOPICS.items()}
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    have = {t.name for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in name if t in have]))
    out = collections.defaultdict(list)
    tf = TfBuffer()
    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
    while r.has_next():
        topic, data, ts = r.read_next()
        k = name[topic]
        m = deserialize_message(data, types[k])
        if k in ("tf", "tf_static"):
            for x in m.transforms:
                tr = x.transform
                tf.add(x.header.frame_id, x.child_frame_id, stamp(x.header),
                       (tr.translation.x, tr.translation.y, yaw_of(tr.rotation)), static=k == "tf_static")
        elif k == "costmap":
            o = m.info.origin
            if abs(yaw_of(o.orientation)) > 1e-6:
                continue
            out[k].append(Grid(ts / 1e9, o.position.x, o.position.y, m.info.resolution, m.info.width,
                               m.info.height, bytes(b & 0xFF for b in m.data)))
        elif k == "scan":
            out[k].append((stamp(m.header), m.header.frame_id, m.angle_min, m.angle_increment, list(m.ranges),
                           m.range_min, m.range_max))
        elif k in ("truth", "odom"):
            p = m.pose.pose
            out[k].append((stamp(m.header), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.angular.z))
        elif k == "decision":
            out[k].append((ts / 1e9, m.data))
    tf.done()
    for k in ("truth", "odom"):
        out[k].sort()
    out["scan"].sort(key=lambda s: s[0])
    return out, tf, have


def odom_w(odom, t):
    if not odom:
        return None
    i = min(range(len(odom)), key=lambda j: abs(odom[j][0] - t))  # noqa: B023
    return odom[i][4] if abs(odom[i][0] - t) < 0.2 else None


def truth_pose(truth, t):
    return interp([q[0] for q in truth], [q[1:4] for q in truth], t)


# ---- 판단마다 ----
def one_decision(rec, t_d, bx, by, data, tf, cart):
    grids, odom = data["costmap"], data["odom"]
    t0 = rec["t_start"]
    it = {"t": round(t_d - t0, 2), "at": [bx, by], "w_at_decision": odom_w(odom, t_d)}
    plans = [t for t, _ in rec.get("plans", []) if t >= t0 - 0.5]
    g0 = grid_before(grids, plans[0]) if plans else None
    it["first_plan_t"] = None if not plans else round(plans[0] - t0, 2)
    it["first_plan_value"] = None if g0 is None else g0.value(bx, by)
    it["first_plan_lethal"] = None if g0 is None else len(g0.lethal_near(bx, by, INSCRIBED_M))
    series = [(round(g.t - t0, 2), g.value(bx, by)) for g in grids if t_d - WIN_S <= g.t <= t_d + WIN_S]
    it["series"] = series
    first = next((g for g in grids if g.t >= (plans[0] if plans else t0) and (g.value(bx, by) or 0) >= BLOCKED), None)
    it["first_blocked_t"] = None if first is None else round(first.t - t0, 2)
    gk = grid_before(grids, t_d)
    if gk is None:
        it["blockers"] = []
        it["label"] = classify(it)
        return it
    near = gk.lethal_near(bx, by, INSCRIBED_M + 0.5 * gk.res)
    it["blockers"] = [{"c": [round(cx, 4), round(cy, 4)], "dist": round(d, 4),
                       "d_surface": round(ks.box_dist(cx, cy, *cart), 4)} for cx, cy, d in near]
    out_cells = {gk.cell(*b["c"]) for b in it["blockers"] if b["d_surface"] > ON_SURFACE_M}
    surf_in = [b for b in it["blockers"] if b["d_surface"] <= ON_SURFACE_M and b["dist"] <= INSCRIBED_M + 1e-9]
    it["needed_outside"] = bool(out_cells) and not surf_in
    # 그 칸이 처음 막힌 costmap 직전 scan 점
    t_mark = first.t if first is not None else gk.t
    pts = []
    for st, frame, a0, da, ranges, rmin, rmax in data["scan"]:
        if not (t_mark - SCAN_BACK_S <= st <= t_mark):
            continue
        Tm = tf.lookup("map", frame, st)
        Tb = tf.lookup("base_footprint", frame, st)
        tp = truth_pose(data["truth"], st)
        if Tm is None or Tb is None or tp is None:
            continue
        Tt = compose(tp, Tb)
        w = odom_w(odom, st)
        for i, r in enumerate(ranges):
            if not (rmin <= r <= rmax) or math.isinf(r) or math.isnan(r):
                continue
            lx, ly = r * math.cos(a0 + i * da), r * math.sin(a0 + i * da)
            mx, my = apply(Tm, lx, ly)
            c = gk.cell(mx, my)
            if c is None or c not in out_cells:
                continue
            ux, uy = apply(Tt, lx, ly)
            pts.append({"t": round(st - t0, 3), "tf": [round(mx, 4), round(my, 4)], "truth": [round(ux, 4), round(uy, 4)],
                        "shift": round(math.hypot(mx - ux, my - uy), 4), "tf_d": round(ks.box_dist(mx, my, *cart), 4),
                        "truth_d": round(ks.box_dist(ux, uy, *cart), 4), "w": w})
    it["outside_points"] = pts
    it["label"] = classify(it)
    return it


def analyse_cell(root, cell, cart):
    legs = sorted((root / cell / "legs").glob(f"{SCENE}_*.json"), key=lambda p: int(p.stem.rsplit("_", 1)[1]))
    bag = root / cell / SCENE / "bag"
    data, tf, have = read_bag(bag)
    missing = [v for v in TOPICS.values() if NS + v not in have]
    decs = [(t, json.loads(s)) for t, s in data["decision"]]
    rows = []
    for f in legs:
        rec = json.loads(f.read_text(encoding="utf-8"))
        for t, d in decs:
            if not (rec["t_start"] <= t <= rec["t_end"]) or d.get("verdict") != "blocked":
                continue
            m = ks.BLOCK_RE.search(d.get("why") or "")
            if not m:
                continue
            it = one_decision(rec, t, float(m.group(1)), float(m.group(2)), data, tf, cart)
            it.update(controller=rec["controller"], run=rec["repeat"])
            rows.append(it)
    return rows, missing


def summary_row(it):
    b = it["blockers"]
    on = sum(x["d_surface"] <= ON_SURFACE_M for x in b)
    pts = it.get("outside_points") or []
    med = (lambda xs: round(statistics.median(xs), 3) if xs else "-")  # noqa: E731
    ws = [abs(p["w"]) for p in pts if p["w"] is not None]
    return (f"| {it['controller'].replace('FollowPathMPPI_G_settle_', '')} | {it['run']} | {it['t']} | {it['first_plan_value']} | "
            f"{it['first_blocked_t']} | {' '.join(f'{t}:{v}' for t, v in it['series'])} | {on}/{len(b)} | "
            f"{max((x['d_surface'] for x in b), default='-')} | {len(pts)} | {med([p['shift'] for p in pts])} | "
            f"{med([p['truth_d'] for p in pts])} | {med(ws)} | {it['w_at_decision']} | **{it['label']}** |")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=ks.SIM)
    ap.add_argument("--cells", nargs="+", default=["D_hall_f", "D_hall_rpp"])
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    cfg = ks.va.sa.mt_cfg(SCENE)
    m = cfg["movers"][ks.placed(SCENE)[0]]
    cart = (m.path[0][0], m.path[0][1], m.size[0], m.size[1])
    res, L = {}, ["| controller | 판 | 판단 s | 첫 계획 때 그 칸 | 처음 막힌 costmap s | 앞뒤 2 s 그 칸 값 | 막은 칸 표면 위/전체 | 막은 칸 표면 거리 최대 m | 바깥 칸 점 수 | TF↔참값 차이 가운데 m | 참값 표면 거리 가운데 m | 그때 |ω| 가운데 | 판단 때 ω | 나눔 |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for cell in a.cells:
        if not (a.root / cell / "legs").is_dir():
            continue
        rows, missing = analyse_cell(a.root, cell, cart)
        lab = conclude([r["label"] for r in rows])
        res[cell] = {"rows": rows, "missing_topics": missing, "conclusion": lab,
                     "counts": dict(collections.Counter(r["label"] for r in rows))}
        L += [summary_row(r) for r in rows]
    head = [f"- {c}: 막힘 판단 {len(x['rows'])}번, 나눔 {x['counts']}, 결론 **{x['conclusion']}**"
            + (f", bag에 없는 토픽 {x['missing_topics']}" if x["missing_topics"] else "") for c, x in res.items()]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "blocked_cause.md").write_text("\n".join(["# 막힌 칸 원인 확인(기준 11.10절)", "", *head, "", *L, ""]),
                                            encoding="utf-8")
    (a.out / "blocked_cause.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n".join(head))
    return 0


if __name__ == "__main__":
    sys.exit(main())
