"""V4s_hall 막힌 칸 원인 확인(기준 11.10절): keeper 막힘 판단마다 (가) · (나) · 둘 다 아님 · 모름.

  source /opt/ros/jazzy/setup.bash
  python3 blocked_cause.py --root ~/gz_runs/mppi_v2_2026-12-09/sim --cells D_hall_f D_hall_rpp --out DIR

판단마다 본다: 막힘 판단 앞뒤 2 s 전역 costmap의 막힌 점 칸 값, keeper가 본 costmap에서 그 칸 중심 0.07 m 안의
장애물 칸(100)과 카트 표면까지 거리, 바깥 장애물 칸마다 그 칸이 처음 장애물이 된 costmap 직전 1.5 s
scan_filtered 점(TF로 옮긴 자리, 참값으로 옮긴 자리, 참값을 시간만 옮겨 맞춘 잔차), 로봇 각속도(odom),
첫 계획 직전 costmap의 그 칸 값. 미지 칸(-1)은 장애물로 세지 않는다."""
import argparse
import array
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
STILL_M = 0.01
STILL_W = 0.1
RING = [(0.4 * math.cos(k * math.pi / 4), 0.4 * math.sin(k * math.pi / 4)) for k in range(8)]  # 자세 맞춤용 가상 점
TAU_MAX = 0.3
TAU_STEP = 0.005
PICK_TOL = 0.005  # keeper가 좌표를 소수 둘째 자리로 적음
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
    """data는 OccupancyGrid 값(부호 있음, -1 = 미지)."""

    def __init__(self, t, ox, oy, res, w, h, data):
        self.t, self.ox, self.oy, self.res, self.w, self.h, self.data = t, ox, oy, res, w, h, data

    def cell(self, x, y):
        mx, my = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        return (mx, my) if 0 <= mx < self.w and 0 <= my < self.h else None

    def value_cell(self, c):
        return None if c is None else self.data[c[1] * self.w + c[0]]

    def value(self, x, y):
        return self.value_cell(self.cell(x, y))

    def center(self, mx, my):
        return self.ox + (mx + 0.5) * self.res, self.oy + (my + 0.5) * self.res

    def pick_blocked(self, x, y, tol=PICK_TOL):
        """반올림된 판단 좌표 ±tol에 걸치는 칸 가운데 99 이상인 칸(여럿이면 좌표에 가까운 칸)."""
        cands = {self.cell(x + dx, y + dy) for dx in (-tol, 0.0, tol) for dy in (-tol, 0.0, tol)}
        hit = [c for c in cands if c is not None and self.value_cell(c) >= BLOCKED]
        if not hit:
            return None
        return min(hit, key=lambda c: math.hypot(self.center(*c)[0] - x, self.center(*c)[1] - y))

    def lethal_near_cell(self, c, r):
        """칸 c 중심에서 r 안(칸 중심 거리)의 장애물 칸 [(칸, cx, cy, 거리)]."""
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
                        out.append(((mx, my), cx, cy, d))
        return out

    def lethal_near(self, x, y, r):
        return [(cx, cy, d) for _, cx, cy, d in self.lethal_near_cell(self.cell(x, y), r)]


def grid_before(grids, t):
    i = bisect.bisect_right([g.t for g in grids], t) - 1
    return grids[i] if i >= 0 else None


def pose_res(Ta, Tb_):
    """두 라이다 자세 차이(둘레 0.4 m 가상 점 8개의 평균 거리, 방향에 치우치지 않음)."""
    return statistics.fmean(math.hypot(apply(Ta, *q)[0] - apply(Tb_, *q)[0], apply(Ta, *q)[1] - apply(Tb_, *q)[1])
                            for q in RING)


def time_fit(ts, vals, Tb, Tm, st):
    """TF 라이다 자세 Tm에 가장 가까운 참값 라이다 자세의 시각 차이: (τ, 남는 차이 m). 참값이 ±TAU_MAX를 못 덮으면 (None, None)."""
    best = (None, None)
    n = int(round(TAU_MAX / TAU_STEP))
    for k in range(-n, n + 1):
        tp = interp(ts, vals, st + k * TAU_STEP)
        if tp is None:
            return None, None
        res = pose_res(Tm, compose(tp, Tb))
        if best[1] is None or res < best[1]:
            best = (k * TAU_STEP, res)
    return best


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---- 판단 하나 나누기 ----
def point_ok(p):
    """시각 차이로 밀린 점: 참값 자리는 표면, 돌던 중, 시간 몫이 2 cm 넘고 남는 몫보다 큼, 정지 yaw 오차는 작음."""
    return (p["truth_d"] <= ON_SURFACE_M and abs(p["w"]) >= TURN_W and p["time_m"] > SHIFT_M
            and p["time_m"] > p["rest_m"] and p["still_m"] <= STILL_M and not p.get("fit_edge"))


def complete(p):
    return all(p.get(k) is not None for k in ("w", "time_m", "rest_m", "still_m"))


def cell_state(points):
    """바깥 칸 하나: True 밀린 점이 과반, False 아님, None 자료가 다 있는 점 없음."""
    comp = [p for p in points if complete(p)]
    if not comp:
        return None
    return sum(point_ok(p) for p in comp) * 2 > len(comp)


def classify(it):
    """it: blocked_cell, first_plan_value, blockers [{d_surface}], outside [{points}]."""
    if it.get("blocked_cell") is None:
        return "모름"
    fpv = it.get("first_plan_value")
    if fpv is None or fpv < 0:
        return "모름"
    if fpv >= BLOCKED:
        return "둘 다 아님"
    b = it.get("blockers") or []
    if not b:
        return "둘 다 아님"
    if any(x["d_surface"] <= ON_SURFACE_M for x in b):
        return "가"
    states = [cell_state(c.get("points") or []) for c in it.get("outside") or []]
    if not states:
        return "모름"
    if any(s is False for s in states):  # 기준 차례: 둘 다 아님이 모름보다 먼저
        return "둘 다 아님"
    return "모름" if any(s is None for s in states) else "나"


def conclude(labels, decision_topic=True):
    if not decision_topic:
        return "결론 없음(판단 토픽 없음)"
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
                               m.info.height, array.array("b", m.data)))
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
def still_yaw(data, tf, t_a, t_b):
    """[t_a, t_b]에서 |ω| < STILL_W인 scan 시각의 TF↔참값 라이다 yaw 차이 가운데(rad). 없으면 None."""
    ts, vals = [q[0] for q in data["truth"]], [q[1:4] for q in data["truth"]]
    errs = []
    for st, frame, *_ in data["scan"]:
        if not (t_a <= st <= t_b):
            continue
        w = odom_w(data["odom"], st)
        Tm, Tb, tp = tf.lookup("map", frame, st), tf.lookup("base_footprint", frame, st), interp(ts, vals, st)
        if w is None or abs(w) >= STILL_W or Tm is None or Tb is None or tp is None:
            continue
        errs.append(abs(wrap(Tm[2] - compose(tp, Tb)[2])))
    return statistics.median(errs) if errs else None


def cell_points(oc, gk, t_mark, data, tf, cart, t0, yaw0):
    """t_mark 직전 SCAN_BACK_S s scan 점 가운데 칸 oc에 떨어지는 점."""
    ts, vals = [q[0] for q in data["truth"]], [q[1:4] for q in data["truth"]]
    pts = []
    for st, frame, a0, da, ranges, rmin, rmax in data["scan"]:
        if not (t_mark - SCAN_BACK_S <= st <= t_mark):
            continue
        Tm = tf.lookup("map", frame, st)
        Tb = tf.lookup("base_footprint", frame, st)
        tp = interp(ts, vals, st)
        if Tm is None or Tb is None or tp is None:
            continue
        Tt = compose(tp, Tb)
        local = []
        for i, r in enumerate(ranges):
            if math.isinf(r) or math.isnan(r) or not (rmin <= r <= rmax):
                continue
            lx, ly = r * math.cos(a0 + i * da), r * math.sin(a0 + i * da)
            if gk.cell(*apply(Tm, lx, ly)) == oc:
                local.append((lx, ly))
        if not local:
            continue
        tau, res = time_fit(ts, vals, Tb, Tm, st)
        tq = None if tau is None else interp(ts, vals, st + tau)
        Tq = None if tq is None else compose(tq, Tb)
        w = odom_w(data["odom"], st)
        for lx, ly in local:
            mx, my = apply(Tm, lx, ly)
            ux, uy = apply(Tt, lx, ly)
            qx, qy = (None, None) if Tq is None else apply(Tq, lx, ly)
            pts.append({"t": st - t0, "tf": [mx, my], "truth": [ux, uy],  # 경계 비교는 원래 값으로
                        "shift": math.hypot(mx - ux, my - uy), "tf_d": ks.box_dist(mx, my, *cart),
                        "truth_d": ks.box_dist(ux, uy, *cart), "w": w, "tau": tau,
                        "time_m": None if Tq is None else math.hypot(qx - ux, qy - uy),
                        "rest_m": None if Tq is None else math.hypot(mx - qx, my - qy),
                        "still_m": None if yaw0 is None else yaw0 * math.hypot(lx, ly),
                        "fit_edge": tau is not None and abs(tau) >= TAU_MAX - 1e-9})
    return pts


def one_decision(rec, t_d, bx, by, data, tf, cart, yaw0=None):
    grids, odom = data["costmap"], data["odom"]
    t0 = rec["t_start"]
    it = {"t": round(t_d - t0, 2), "at": [bx, by], "w_at_decision": odom_w(odom, t_d)}
    plans = [t for t, _ in rec.get("plans", []) if t >= t0]  # goal 뒤 계획만
    it["first_plan_t"] = None if not plans else round(plans[0] - t0, 2)
    gk = grid_before(grids, t_d)
    blocked = None if gk is None else gk.pick_blocked(bx, by)
    it["blocked_cell"] = blocked
    if blocked is None:  # keeper가 본 costmap을 찾지 못함
        it["label"] = classify(it)
        return it
    cx, cy = gk.center(*blocked)
    it["blocked_center"] = [round(cx, 4), round(cy, 4)]
    g0 = grid_before(grids, plans[0]) if plans else None
    it["first_plan_value"] = None if g0 is None else g0.value(cx, cy)
    i0 = 0 if g0 is None else grids.index(g0)
    upto = [g for g in grids[i0:] if g.t <= t_d]  # 첫 계획 costmap부터 판단 전까지
    it["series"] = [(round(g.t - t0, 2), g.value(cx, cy)) for g in grids if t_d - WIN_S <= g.t <= t_d + WIN_S]
    first = next((g for g in upto if (g.value(cx, cy) or 0) >= BLOCKED), None)
    it["first_blocked_t"] = None if first is None else round(first.t - t0, 2)
    near = gk.lethal_near_cell(blocked, INSCRIBED_M)
    it["blockers"] = [{"cell": c, "c": [x, y], "dist": d, "d_surface": ks.box_dist(x, y, *cart)} for c, x, y, d in near]
    it["outside"] = []
    if not any(b["d_surface"] <= ON_SURFACE_M for b in it["blockers"]):
        for bl in it["blockers"]:
            mark = next((g for g in upto if (g.value(*bl["c"]) or 0) >= LETHAL), None)
            t_mark = gk.t if mark is None else mark.t
            it["outside"].append({"cell": bl["cell"], "t_mark": round(t_mark - t0, 2),
                                  "points": cell_points(bl["cell"], gk, t_mark, data, tf, cart, t0, yaw0)})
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
            if "yaw0" not in rec:
                rec["yaw0"] = still_yaw(data, tf, rec["t_start"], rec["t_end"])
            it = one_decision(rec, t, float(m.group(1)), float(m.group(2)), data, tf, cart, rec["yaw0"])
            it["still_yaw_rad"] = rec["yaw0"]
            it.update(controller=rec["controller"], run=rec["repeat"])
            rows.append(it)
    return rows, missing, have


TABLE_HEAD = ["| controller | 판 | 판단 s | 첫 계획 때 그 칸 | 처음 막힌 costmap s | 앞뒤 2 s 그 칸 값 | 막은 칸 표면 위/전체 | 막은 칸 표면 거리 최대 m | 바깥 칸마다 밀린 점/자료 다 있는 점(전체) | TF↔참값 차이 가운데 m | 참값 표면 거리 가운데 m | 그때 각속도 크기 가운데 | 맞춘 τ 가운데 s | 시간 몫 가운데 m | 남는 몫 가운데 m | 정지 yaw 오차 rad | 판단 때 ω | 나눔 |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]


def summary_row(it):
    b = it.get("blockers") or []
    on = sum(x["d_surface"] <= ON_SURFACE_M for x in b)
    pts = [p for c in it.get("outside") or [] for p in c["points"]]
    comp = [p for p in pts if complete(p)]
    med = (lambda xs: round(statistics.median(xs), 3) if xs else "-")  # noqa: E731
    cells = " ".join(f"{sum(point_ok(p) for p in c['points'] if complete(p))}/"
                     f"{sum(complete(p) for p in c['points'])}({len(c['points'])})" for c in it.get("outside") or []) or "-"
    return (f"| {it['controller'].replace('FollowPathMPPI_G_settle_', '')} | {it['run']} | {it['t']} | "
            f"{it.get('first_plan_value')} | {it.get('first_blocked_t')} | "
            f"{' '.join(f'{t}:{v}' for t, v in it.get('series', []))} | {on}/{len(b)} | "
            f"{max((round(x['d_surface'], 4) for x in b), default='-')} | {cells} | {med([p['shift'] for p in comp])} | "
            f"{med([p['truth_d'] for p in comp])} | {med([abs(p['w']) for p in comp])} | "
            f"{med([p['tau'] for p in comp])} | {med([p['time_m'] for p in comp])} | {med([p['rest_m'] for p in comp])} | "
            f"{it.get('still_yaw_rad') if it.get('still_yaw_rad') is None else round(it['still_yaw_rad'], 4)} | {it['w_at_decision']} | "
            f"**{it['label']}** |")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=ks.SIM)
    ap.add_argument("--cells", nargs="+", default=["D_hall_f", "D_hall_rpp"])
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    cfg = ks.va.sa.mt_cfg(SCENE)
    m = cfg["movers"][ks.placed(SCENE)[0]]
    cart = (m.path[0][0], m.path[0][1], m.size[0], m.size[1])
    res, L = {}, list(TABLE_HEAD)
    for cell in a.cells:
        if not (a.root / cell / "legs").is_dir():
            continue
        rows, missing, have = analyse_cell(a.root, cell, cart)
        lab = conclude([r["label"] for r in rows], decision_topic=NS + TOPICS["decision"] in have)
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
