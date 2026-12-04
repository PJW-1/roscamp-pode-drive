"""12-03 실물 주문 판 3(장애물을 둔 판) bag으로 '장애물 옆 멈칫' 가설 (1)~(3)을 시각별로 나란히 본다.

python3 e1_analyze.py <bag 폴더> <1 cm 지도 yaml> <fleet jsonl> <out 폴더>

시각별(0.25 s): 자세(map, tf map→odom ∘ odom→base_footprint), pode_fsm 상태, cmd_vel(vx, wz),
지도에 없는 scan 점(1 cm 지도 막힌 칸에서 TAU 넘게 떨어진 점, 로봇 1.0 m 안), 그 가장 가까운 점까지 거리,
전역 경로(/plan, 최신) 앞 1.0 m가 그 점들에 가장 가까이 가는 거리,
경로 앞 0.5 m 위 국소 costmap 비용(최댓값, 253 이상 칸 수, 1~252 칸 수).
"""
import bisect
import json
import math
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TAU = 0.05  # 지도 막힌 칸에서 이만큼 넘게 떨어진 scan 점만 '지도에 없는 점'
NEAR = 1.0  # 로봇에서 이 거리 안의 점만 본다
AHEAD = 1.0  # 경로 앞 이 길이만 장애물 거리로 본다
COST_AHEAD = 0.5  # 경로 앞 이 길이 위 costmap 비용
NS = "/pode2"


def load_pgm(path):
    data = Path(path).read_bytes()
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] != b"\n":
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    i += 1
    w, h, mx = int(parts[1]), int(parts[2]), int(parts[3])
    img = np.frombuffer(data[i:i + w * h], dtype=np.uint8).reshape(h, w)
    return img, mx


def load_map(yaml_path):
    m = yaml.safe_load(open(yaml_path))
    img, mx = load_pgm(Path(yaml_path).parent / m["image"])
    occ = (255 - img.astype(float)) / 255.0 > m["occupied_thresh"]
    occ = occ[::-1]  # 행 0 = y 최소
    res, ox, oy = m["resolution"], m["origin"][0], m["origin"][1]
    r = int(math.ceil(TAU / res))
    # 막힌 칸을 TAU만큼 넓힌 표(원판)
    near = np.zeros_like(occ)
    ys, xs = np.nonzero(occ)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy > r * r:
                continue
            yy, xx = ys + dy, xs + dx
            ok = (yy >= 0) & (yy < occ.shape[0]) & (xx >= 0) & (xx < occ.shape[1])
            near[yy[ok], xx[ok]] = True
    return near, res, ox, oy


def on_map(near, res, ox, oy, x, y):
    c, r = int((x - ox) / res), int((y - oy) / res)
    if r < 0 or c < 0 or r >= near.shape[0] or c >= near.shape[1]:
        return True  # 지도 밖은 지도에 있는 것으로 친다(바깥)
    return bool(near[r, c])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag, topics):
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    rd.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while rd.has_next():
        topic, raw, t = rd.read_next()
        out[topic].append((t * 1e-9, deserialize_message(raw, cls[topic])))
    return out


def latest(series, ts, t):
    i = bisect.bisect_right(ts, t) - 1
    return series[i][1] if i >= 0 else None


def main():
    bag, map_yaml, fleet, out = Path(sys.argv[1]), sys.argv[2], sys.argv[3], Path(sys.argv[4])
    out.mkdir(parents=True, exist_ok=True)
    near, res, ox, oy = load_map(map_yaml)
    topics = [f"{NS}/{t}" for t in ("tf", "tf_static", "scan", "plan", "local_costmap/costmap", "state", "cmd_vel", "odom")]
    d = read(bag, topics)
    # tf: map→odom, odom→base_footprint
    m2o, o2b = [], []
    for t, msg in d[f"{NS}/tf"]:
        for tr in msg.transforms:
            p, q = tr.transform.translation, tr.transform.rotation
            v = (t, (p.x, p.y, yaw_of(q)))
            if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                m2o.append(v)
            elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                o2b.append(v)
    tm, to = [a for a, _ in m2o], [a for a, _ in o2b]
    # 고정 변환: base_footprint → scan 틀(사슬)
    static = {}
    for _, msg in d[f"{NS}/tf_static"]:
        for tr in msg.transforms:
            p_, q_ = tr.transform.translation, tr.transform.rotation
            static[tr.child_frame_id] = (tr.header.frame_id, (p_.x, p_.y, yaw_of(q_)))
    scan_frame = d[f"{NS}/scan"][0][1].header.frame_id.lstrip("/")
    chain, f = [], scan_frame
    while f in static and f != "base_footprint":
        parent, tf_ = static[f]
        chain.append(tf_)
        f = parent
    lx, ly_, lyaw = 0.0, 0.0, 0.0
    for tx, ty, tyaw in reversed(chain):  # base에서 레이저 쪽으로 합성
        c_, s_ = math.cos(lyaw), math.sin(lyaw)
        lx, ly_, lyaw = lx + c_ * tx - s_ * ty, ly_ + s_ * tx + c_ * ty, lyaw + tyaw
    laser = (lx, ly_, lyaw)
    print(f"scan frame {scan_frame}, chain to {f}, base->laser {tuple(round(v, 4) for v in laser)}")

    def pose(t):
        a, b = latest(m2o, tm, t), latest(o2b, to, t)
        if a is None or b is None:
            return None
        c, s = math.cos(a[2]), math.sin(a[2])
        return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])

    fleet_ev = []
    for line in open(fleet, encoding="utf-8"):
        e = json.loads(line)
        if e.get("out") == "EventOut" and e.get("robot") == "pode2":
            fleet_ev.append((e["t"], e["code"], e.get("detail", "")))
    # 상태 줄
    states = [(t, m.state, m.current_goal) for t, m in d[f"{NS}/state"]]
    st_t = [t for t, *_ in states]
    # 시각 맞춤: 관제 LOCAL_YIELD wait 시각과 bag의 상태(BLOCKED · WAITING 등) 바뀜을 나란히 적는다
    trans, prev = [], None
    for t, s, g in states:
        if s != prev:
            trans.append((t, s, g))
            prev = s
    ly = [e for e in fleet_ev if e[1] == "LOCAL_YIELD"]
    seg = [e for e in fleet_ev if e[1] in ("SEGMENT_DONE", "ORDER_SENT")]
    # 창: 마지막 주문(P-1로) ORDER_SENT부터 끝까지(관제 시계). bag 시계와의 차는 아래에서 고른다
    t_lo = next(t for t, c, x in fleet_ev if c == "ORDER_SENT" and "P-1" in x) - 2.0
    t_hi = max(t for t, *_ in fleet_ev) + 2.0
    scans, plans, cms, cmds = d[f"{NS}/scan"], d[f"{NS}/plan"], d[f"{NS}/local_costmap/costmap"], d[f"{NS}/cmd_vel"]
    sc_t, pl_t, cm_t, cd_t = ([a for a, _ in x] for x in (scans, plans, cms, cmds))
    bag_lo, bag_hi = scans[0][0], scans[-1][0]
    lines = [f"bag {bag_lo:.1f}~{bag_hi:.1f}, fleet window {t_lo:.1f}~{t_hi:.1f}",
             "fleet events (t, code, detail): " + json.dumps([(round(t, 1), c, x) for t, c, x in seg + ly]),
             "bag state transitions (t, state, goal): " + json.dumps([(round(t, 1), s, g) for t, s, g in trans])]
    rows = []
    t = max(t_lo, bag_lo)
    while t <= min(t_hi, bag_hi):
        p = pose(t)
        sc = latest(scans, sc_t, t)
        pl = latest(plans, pl_t, t)
        cm = latest(cms, cm_t, t)
        cmd = latest(cmds, cd_t, t)
        st = latest([(a, (s, g)) for a, s, g in states], st_t, t)
        row = {"t": round(t, 2)}
        if p:
            row["pose"] = [round(v, 3) for v in p]
        row["state"] = st[0] if st else None
        if cmd:
            row["vx"], row["wz"] = round(cmd.linear.x, 3), round(cmd.angular.z, 3)
        obs = []
        if p and sc:
            for k, r in enumerate(sc.ranges):
                if not (sc.range_min < r < min(sc.range_max, NEAR)):
                    continue
                a = sc.angle_min + k * sc.angle_increment + laser[2] + p[2]
                c0, s0 = math.cos(p[2]), math.sin(p[2])
                bx, by = p[0] + c0 * laser[0] - s0 * laser[1], p[1] + s0 * laser[0] + c0 * laser[1]
                x, y = bx + r * math.cos(a), by + r * math.sin(a)
                if not on_map(near, res, ox, oy, x, y):
                    obs.append((x, y))
        row["obs_n"] = len(obs)
        if obs and p:
            row["obs_min_m"] = round(min(math.dist(o, p[:2]) for o in obs), 3)
        if pl and p and pl.poses:
            pts = [(q.pose.position.x, q.pose.position.y) for q in pl.poses]
            i0 = min(range(len(pts)), key=lambda i: math.dist(pts[i], p[:2]))
            ahead, s_acc, cost_pts = [pts[i0]], 0.0, [pts[i0]]
            for i in range(i0 + 1, len(pts)):
                s_acc += math.dist(pts[i], pts[i - 1])
                if s_acc > AHEAD:
                    break
                ahead.append(pts[i])
                if s_acc <= COST_AHEAD:
                    cost_pts.append(pts[i])
            row["plan_off_m"] = round(math.dist(pts[i0], p[:2]), 3)
            if obs:
                row["plan_obs_min_m"] = round(min(math.dist(a, o) for a in ahead for o in obs), 3)
            if cm:
                info = cm.info
                arr = np.array(cm.data, dtype=np.int16).reshape(info.height, info.width)
                costs = []
                for x, y in cost_pts:
                    c = int((x - info.origin.position.x) / info.resolution)
                    r = int((y - info.origin.position.y) / info.resolution)
                    if 0 <= r < info.height and 0 <= c < info.width:
                        costs.append(int(arr[r, c]))
                if costs:
                    # OccupancyGrid 값: 100 = 치명(lethal), 99 = inscribed, 1~98 = 패딩
                    row["cost_max"] = max(costs)
                    row["cost_ge99"] = sum(1 for c in costs if c >= 99)
                    row["cost_pad"] = sum(1 for c in costs if 1 <= c <= 98)
        rows.append(row)
        t += 0.25
    (out / "timeline.jsonl").write_text("\n".join(json.dumps(r) for r in rows), encoding="utf-8")
    neg = [r for r in rows if r.get("vx") is not None and r["vx"] < -0.005]
    lines.append(f"samples {len(rows)}, cmd vx<0 samples {len(neg)} at t " + json.dumps([r['t'] for r in neg][:40]))
    (out / "summary.txt").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
