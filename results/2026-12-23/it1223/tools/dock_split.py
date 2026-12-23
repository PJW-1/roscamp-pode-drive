"""도킹 단계마다 벽 각도(라이다)와 바퀴 각도를 나란히 낸다: dock_phase.py <mcap> <관제 기록> <로봇>"""
import json, math, sys, time
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, rec, bot = sys.argv[1:4]
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
docks, cur = [], None
for l in open(rec):
    if "dock" not in l.lower(): continue
    try: x = json.loads(l)
    except ValueError: continue
    if x.get("out") == "DockCmd" and x["robot"] == bot: cur = [x["dock_id"], [], None]; docks.append(cur)
    elif x.get("in") == "on_dock_feedback" and x["args"][0] == bot and cur: cur[1].append((x["t"], x["args"][2]))
    elif x.get("in") == "on_dock_result" and x["args"][0] == bot and cur: cur[2] = (x["t"], x["args"][2:])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(bag, "mcap"), rosbag2_py.ConverterOptions("", ""))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
lo = min(d[1][0][0] for d in docks if d[1]) - 3
scans, odo = [], []
try:
    while r.has_next():
        n, d, t = r.read_next(); t /= 1e9; k = n.rsplit("/", 1)[-1]
        if t < lo: continue
        if k == "scan": scans.append((t, d, n))
        elif k == "odom": m = deserialize_message(d, get_message(ty[n])); odo.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation), m.twist.twist.angular.z))
except Exception as e: print("읽기 끝", str(e)[:60])
odo = np.array(odo); uy = np.unwrap(odo[:, 3])
def walls(t0, t1):
    ms = [deserialize_message(d, get_message(ty[n])) for t, d, n in scans if t0 <= t <= t1]
    if not ms: return "스캔 없음"
    m = ms[0]; R = np.array([[v if math.isfinite(v) and v > .05 else np.nan for v in s.ranges] for s in ms if len(s.ranges) == len(m.ranges)])
    import warnings; warnings.simplefilter("ignore"); med = np.nanmedian(R, axis=0)
    a = m.angle_min + np.arange(len(med)) * m.angle_increment + math.pi; x, y = -0.017 + med * np.cos(a), med * np.sin(a); out = []
    for name, deg in (("앞", 0), ("왼", 90), ("뒤", 180), ("오른", 270)):
        d = math.radians(deg); u = x * math.cos(d) + y * math.sin(d); v = -x * math.sin(d) + y * math.cos(d)
        ok = np.isfinite(u) & (u > .085) & (u < .8) & (np.abs(v) < .25); U, V = u[ok], v[ok]; best = None
        for i in range(0, len(U), 2):
            for j in range(i + 6, len(U), 5):
                if abs(V[j] - V[i]) < .05: continue
                k = (U[j] - U[i]) / (V[j] - V[i])
                if abs(k) > .6: continue
                b = np.abs(U - U[i] - k * (V - V[i])) < .006
                if best is None or b.sum() > best.sum(): best = b
        if best is None or best.sum() < 45 or np.ptp(V[best]) < .2: continue
        k, c = np.polyfit(V[best], U[best], 1); out.append(f"{name} {c * 100:.1f}cm {math.degrees(math.atan(k)):+.1f}도")
    return ", ".join(out)
at = lambda t: math.degrees(np.interp(t, odo[:, 0], uy))
import re
def ang(t0, t1):
    v = [float(s) for s in re.findall(r"([+-]\d+\.\d)도", walls(t0, t1))]
    return (sum(v) / len(v), max(v) - min(v), len(v)) if v else None
ym = lambda a, b: math.degrees(np.median(uy[(odo[:, 0] > a) & (odo[:, 0] < b)]))
print("자리 시각 | 벽맞춤 전 실제 | 노드가 쓴 마커 각도 | 마커 오차 | 바퀴 오차 | 최종 실제(라이다) | 보고")
for name, ph, res in docks:
    b = [t for t, p in ph if p == "ALIGN_WALL"]
    if not b or not res or not res[1][0]: continue
    b = b[0]; e = res[0]
    try:
        y0, y1 = ym(b - .45, b - .08), ym(e + .8, e + 3); A, B = ang(b - .45, b + .02), ang(e + .8, e + 4)
        if not A or not B: print(name, "벽 부족"); continue
        rep = res[1][3]; h = y0 - (y1 - rep - 90)          # wall_yaw = yaw - h, 끝 목표 = wall_yaw + 90
        slip = (B[0] - A[0] + 90) - (y1 - y0)              # 실제로 돈 각도 - 바퀴가 말한 각도
        print(f"{name:8s} {time.strftime('%m-%d %T', time.localtime(b))} | {A[0]:+5.1f}({A[2]}면, 폭 {A[1]:.1f}) | {h:+5.1f} | {h - A[0]:+5.1f} | {slip:+5.1f} | {B[0]:+5.1f}({B[2]}면, 폭 {B[1]:.1f}) | {rep:+.2f}")
    except Exception as x: print(name, "계산 못함", str(x)[:80])
