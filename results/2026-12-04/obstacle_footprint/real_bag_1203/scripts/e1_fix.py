"""e1_more.py 고침(Codex 검토 9aaa46b5): (a) 국소 costmap 틀을 bag에서 읽고 그 틀의 자세로 앞 띠를 본다, 띠 칸은 중복 없이 센다
(b) 머문 덩어리는 scan마다 칸을 한 번만 센다(scan 수의 30 % 넘게 본 칸) (c) 그 덩어리와 /plan 거리
(d) RECOVERING 앞 3 s의 cmd_vel 출처: 명령 시각 0.03 s 안에 FollowPathMPPI_G/compute_ms가 있으면 MPPI 쪽(지연 보상 shim이 안쪽을 부름), 없으면 RotationShim 쪽.
python3 e1_fix.py <bag> <map yaml> <out>"""
import bisect
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import e1_analyze as E  # noqa: E402

bag, map_yaml, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
near, res, ox, oy = E.load_map(map_yaml)
NS = E.NS
d = E.read(bag, [f"{NS}/{t}" for t in ("tf", "scan", "local_costmap/costmap", "state", "cmd_vel", "plan",
                                        "FollowPathMPPI_G/compute_ms")])
m2o, o2b = [], []
for t, msg in d[f"{NS}/tf"]:
    for tr in msg.transforms:
        p, q = tr.transform.translation, tr.transform.rotation
        v = (t, (p.x, p.y, E.yaw_of(q)))
        if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
            m2o.append(v)
        elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
            o2b.append(v)
tm, to = [a for a, _ in m2o], [a for a, _ in o2b]


def pose_map(t):
    a, b = E.latest(m2o, tm, t), E.latest(o2b, to, t)
    if a is None or b is None:
        return None
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def pose_odom(t):
    return E.latest(o2b, to, t)


LASER = (-0.017, 0.0, math.pi)
T0, T1, Z = 1796294930.0, 1796294949.0, 1796294900
lines = []
# (b) scan마다 칸 한 번
grid, nscan = Counter(), 0
for t, sc in d[f"{NS}/scan"]:
    if not (T0 <= t <= T1):
        continue
    p = pose_map(t)
    if p is None:
        continue
    nscan += 1
    c0, s0 = math.cos(p[2]), math.sin(p[2])
    bx, by = p[0] + c0 * LASER[0] - s0 * LASER[1], p[1] + s0 * LASER[0] + c0 * LASER[1]
    seen = set()
    for k, r in enumerate(sc.ranges):
        if not (sc.range_min < r < 1.0):
            continue
        a = sc.angle_min + k * sc.angle_increment + LASER[2] + p[2]
        x, y = bx + r * math.cos(a), by + r * math.sin(a)
        if not E.on_map(near, res, ox, oy, x, y):
            seen.add((math.floor(x / 0.025), math.floor(y / 0.025)))
    grid.update(seen)
persist = sorted(((c, k) for k, c in grid.items() if c >= 0.3 * nscan), reverse=True)
cells = [(k[0] * 0.025 + 0.0125, k[1] * 0.025 + 0.0125, c) for c, k in persist]
lines.append(f"(b) scans in leg {nscan}; cells seen in >=30% of scans (counted once per scan): {len(cells)}")
lines.append("    cells (x, y, scans): " + json.dumps([(round(x, 3), round(y, 3), c) for x, y, c in cells[:40]]))
# (c) 경로와 거리
for t, m in d[f"{NS}/plan"]:
    if not (T0 - 1 <= t <= T1):
        continue
    pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
    if cells and pts:
        dm = min(math.dist(p_, (x, y)) for p_ in pts for x, y, _ in cells)
        lines.append(f"(c) plan at {t - Z:.2f}: {len(pts)} pts, min dist to those cells {dm:.3f} m")
# (a) 앞 띠, 틀 맞춤, 칸 중복 없이
states = [(t, m.state) for t, m in d[f"{NS}/state"]]
st_t = [t for t, _ in states]
frames = Counter(cm.header.frame_id for t, cm in d[f"{NS}/local_costmap/costmap"])
lines.append(f"(a) local costmap frame_id counts: {dict(frames)}")
rows = []
for t, cm in d[f"{NS}/local_costmap/costmap"]:
    if not (T0 <= t <= T1):
        continue
    fr = cm.header.frame_id.lstrip("/")
    p = pose_odom(t) if fr == "odom" else pose_map(t) if fr == "map" else None
    if p is None:
        continue
    info = cm.info
    arr = np.array(cm.data, dtype=np.int16).reshape(info.height, info.width)
    cellset = set()
    for fwd in np.arange(0.04, 0.30, 0.005):
        for lat in np.arange(-0.056, 0.0561, 0.005):
            x = p[0] + fwd * math.cos(p[2]) - lat * math.sin(p[2])
            y = p[1] + fwd * math.sin(p[2]) + lat * math.cos(p[2])
            c = math.floor((x - info.origin.position.x) / info.resolution)
            r = math.floor((y - info.origin.position.y) / info.resolution)
            if 0 <= r < info.height and 0 <= c < info.width:
                cellset.add((r, c))
    vals = [int(arr[r, c]) for r, c in cellset]
    i = bisect.bisect_right(st_t, t) - 1
    rows.append((round(t - Z, 2), states[i][1] if i >= 0 else None, len(vals), max(vals) if vals else None,
                 sum(v >= 99 for v in vals), sum(v == 100 for v in vals)))
lines.append("(a) front band 0.04~0.30 m ahead, half width 0.056 m, unique cells (t, state, cells, max, n>=99, n==100): " + json.dumps(rows))
# (d) RECOVERING 앞 3 s 명령 출처
comp = [t for t, _ in d[f"{NS}/FollowPathMPPI_G/compute_ms"]]
starts, prev = [], None
for t, s in states:
    if s == "RECOVERING" and prev != "RECOVERING" and T0 <= t <= T1:
        starts.append(t)
    prev = s
for ts in starts:
    seg = [(t, m.linear.x, m.angular.z) for t, m in d[f"{NS}/cmd_vel"] if ts - 3.0 <= t <= ts]
    out_rows = []
    for t, vx, wz in seg:
        j = bisect.bisect_left(comp, t - 0.03)
        src = "mppi" if j < len(comp) and comp[j] <= t + 0.03 else "rot"
        out_rows.append((round(t - Z, 2), round(vx, 3), round(wz, 3), src))
    n_stop_mppi = sum(1 for r in out_rows if r[3] == "mppi" and abs(r[1]) < 0.005)
    n_rot = sum(1 for r in out_rows if r[3] == "rot")
    lines.append(f"(d) RECOVERING at {ts - Z:.2f}: 3 s before: cmds {len(out_rows)}, mppi vx~0 {n_stop_mppi}, rotation-shim-like (no compute_ms) {n_rot}")
    lines.append("    " + json.dumps(out_rows))
# (e) 후진 명령(vx < -0.005) 전체의 출처
rev = []
for t, m in d[f"{NS}/cmd_vel"]:
    if T0 <= t <= T1 and m.linear.x < -0.005:
        j = bisect.bisect_left(comp, t - 0.03)
        rev.append((round(t - Z, 2), round(m.linear.x, 3), "mppi" if j < len(comp) and comp[j] <= t + 0.03 else "rot"))
lines.append(f"(e) reverse cmds in leg {len(rev)}, from mppi {sum(r[2] == 'mppi' for r in rev)}: " + json.dumps(rev))
# (f) 다리 전체 명령 출처: 제자리 회전(vx 0, compute_ms 없음) 시간
allc = [(t, m.linear.x, m.angular.z) for t, m in d[f"{NS}/cmd_vel"] if T0 <= t <= T1]
rot_n = sum(1 for t, vx, wz in allc if abs(vx) < 0.005 and not (lambda j: j < len(comp) and comp[j] <= t + 0.03)(bisect.bisect_left(comp, t - 0.03)))
lines.append(f"(f) cmds in leg {len(allc)}, vx~0 without compute_ms (rotation shim) {rot_n}")
(out / "fix.txt").write_text("\n".join(lines), encoding="utf-8")
print("\n".join(lines)[:6000])
