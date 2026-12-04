"""e1_analyze.py 보충: (a) 창 동안 같은 자리에 머문 '지도에 없는 점' 덩어리(상자 후보) (b) 전체 해상도 cmd_vel 후진 표본과 그때 상태
(c) 로봇 진행 방향 앞 0.30 m · 반폭 0.056 m 띠 안 국소 costmap 칸 값(99 이상 수). python3 e1_more.py <bag> <map yaml> <out>"""
import json, math, sys, bisect
from collections import Counter
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import e1_analyze as E

bag, map_yaml, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
near, res, ox, oy = E.load_map(map_yaml)
NS = E.NS
d = E.read(bag, [f"{NS}/{t}" for t in ("tf", "tf_static", "scan", "local_costmap/costmap", "state", "cmd_vel", "plan")])
m2o, o2b = [], []
for t, msg in d[f"{NS}/tf"]:
    for tr in msg.transforms:
        p, q = tr.transform.translation, tr.transform.rotation
        v = (t, (p.x, p.y, E.yaw_of(q)))
        if tr.header.frame_id == "map" and tr.child_frame_id == "odom": m2o.append(v)
        elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint": o2b.append(v)
tm, to = [a for a, _ in m2o], [a for a, _ in o2b]
def pose(t):
    a, b = E.latest(m2o, tm, t), E.latest(o2b, to, t)
    if a is None or b is None: return None
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])
LASER = (-0.017, 0.0, math.pi)
T0, T1 = 1796294930.0, 1796294949.0  # O_OUT → E-1 nav_goal 다리(관제 SEGMENT_DONE 사이)
grid = Counter()
nscan = 0
for t, sc in d[f"{NS}/scan"]:
    if not (T0 <= t <= T1): continue
    p = pose(t)
    if p is None: continue
    nscan += 1
    c0, s0 = math.cos(p[2]), math.sin(p[2])
    bx, by = p[0] + c0 * LASER[0] - s0 * LASER[1], p[1] + s0 * LASER[0] + c0 * LASER[1]
    for k, r in enumerate(sc.ranges):
        if not (sc.range_min < r < 1.0): continue
        a = sc.angle_min + k * sc.angle_increment + LASER[2] + p[2]
        x, y = bx + r * math.cos(a), by + r * math.sin(a)
        if not E.on_map(near, res, ox, oy, x, y):
            grid[(int(x / 0.025), int(y / 0.025))] += 1
# 많이 본 칸(scan의 30 % 넘게)
persist = sorted(((c, k) for k, c in grid.items() if c >= 0.3 * nscan), reverse=True)
cells = [(k[0] * 0.025 + 0.0125, k[1] * 0.025 + 0.0125, c) for c, k in persist]
lines = [f"scans in leg {nscan}; persistent not-on-map cells (>=30% of scans): {len(cells)}"]
lines.append("cells (x, y, hits): " + json.dumps([(round(x, 3), round(y, 3), c) for x, y, c in cells[:40]]))
# 경로(그 다리의 /plan 들) 와 덩어리 칸의 최소 거리
plans = [(t, m) for t, m in d[f"{NS}/plan"] if T0 - 1 <= t <= T1]
for t, m in plans:
    pts = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
    if cells and pts:
        dm = min(math.dist(p_, (x, y)) for p_ in pts for x, y, _ in cells)
        lines.append(f"plan at {t - 1796294900:.2f}: {len(pts)} pts, min dist to persistent cells {dm:.3f} m, start {tuple(round(v,3) for v in pts[0])} end {tuple(round(v,3) for v in pts[-1])}")
# (b) 전체 해상도 후진 표본
states = [(t, m.state) for t, m in d[f"{NS}/state"]]
st_t = [t for t, _ in states]
neg = []
for t, m in d[f"{NS}/cmd_vel"]:
    if T0 <= t <= T1 + 0.0 and m.linear.x < -0.005:
        i = bisect.bisect_right(st_t, t) - 1
        neg.append((round(t - 1796294900, 2), round(m.linear.x, 3), round(m.angular.z, 3), states[i][1] if i >= 0 else None))
tot = sum(1 for t, _ in d[f"{NS}/cmd_vel"] if T0 <= t <= T1)
lines.append(f"cmd_vel in leg {tot}, vx<-0.005: {len(neg)} -> " + json.dumps(neg))
# (c) 진행 방향 앞 0.30 m, 반폭 0.056 m 띠 안 costmap 칸
cms = d[f"{NS}/local_costmap/costmap"]
rows = []
for t, cm in cms:
    if not (T0 <= t <= T1): continue
    p = pose(t)
    if p is None: continue
    info = cm.info
    arr = np.array(cm.data, dtype=np.int16).reshape(info.height, info.width)
    vals = []
    for fwd in np.arange(0.04, 0.30, 0.0125):
        for lat in np.arange(-0.056, 0.0561, 0.0125):
            x = p[0] + fwd * math.cos(p[2]) - lat * math.sin(p[2]); y = p[1] + fwd * math.sin(p[2]) + lat * math.cos(p[2])
            c = int((x - info.origin.position.x) / info.resolution); r = int((y - info.origin.position.y) / info.resolution)
            if 0 <= r < info.height and 0 <= c < info.width: vals.append(int(arr[r, c]))
    i = bisect.bisect_right(st_t, t) - 1
    rows.append((round(t - 1796294900, 2), states[i][1] if i >= 0 else None, max(vals) if vals else None, sum(v >= 99 for v in vals), sum(v == 100 for v in vals)))
lines.append("front band (t, state, max, n>=99, n==100) every costmap: " + json.dumps(rows))
(out / "more.txt").write_text("\n".join(lines), encoding="utf-8")
print("\n".join(lines))
