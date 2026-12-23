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
for name, ph, res in docks:
    if not ph or not res: continue
    base = at(ph[0][0]); print(f"\n### {name} {time.strftime('%T', time.localtime(ph[0][0]))} 보고 {[round(v, 2) if isinstance(v, float) else v for v in res[1]]}")
    for i, (t, p) in enumerate(ph):
        e = ph[i + 1][0] if i + 1 < len(ph) else res[0]
        print(f"  {p:13s} {e - t:5.1f}초  바퀴로 돈 각도 {at(e) - at(t):+7.2f}  끝 0.3초의 벽 각도(반시계 +): {walls(e - .3, e + .05)}")
    print(f"  멈춘 뒤 1~4초: {walls(res[0] + 1, res[0] + 4)}")
