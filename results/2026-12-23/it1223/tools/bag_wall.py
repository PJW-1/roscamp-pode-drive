"""bag에서 로봇이 서 있던 구간마다 라이다로 벽 각도를 잰다: bag_wall.py <mcap> <시작 HH:MM:SS> <끝> ..."""
import math, sys, time, datetime
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(sys.argv[1], "mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
day = datetime.date.today().isoformat()
sec = lambda s: time.mktime(time.strptime(f"{day} {s}", "%Y-%m-%d %H:%M:%S"))
wins = [(sec(a), sec(b), f"{a}~{b}") for a, b in zip(sys.argv[2::2], sys.argv[3::2])]
S = {w: [] for w in wins}; P = {w: [] for w in wins}; O = {w: [] for w in wins}
try:
    while r.has_next():
        n, d, t = r.read_next(); t /= 1e9; k = n.rsplit("/", 1)[-1]
        if k not in ("scan", "state", "odom"): continue
        for w in wins:
            if w[0] <= t <= w[1]:
                m = deserialize_message(d, get_message(types[n]))
                (S if k == "scan" else P if k == "state" else O)[w].append(m)
except Exception as e: print("읽기 끝:", str(e)[:90])
def fit(U, V):
    best = None
    for i in range(0, len(U), 2):
        for j in range(i + 6, len(U), 5):
            if abs(V[j] - V[i]) < 0.05: continue
            k = (U[j] - U[i]) / (V[j] - V[i])
            if abs(k) > 0.4: continue
            n = np.abs(U - U[i] - k * (V - V[i])) < 0.006
            if best is None or n.sum() > best.sum(): best = n
    return best
for w in wins:
    if not S[w]: print(w[2], "스캔 없음"); continue
    n = len(S[w][0].ranges); m = S[w][0]
    R = np.array([[x if math.isfinite(x) and x > .05 else np.nan for x in s.ranges] for s in S[w][::max(1, len(S[w]) // 40)] if len(s.ranges) == n])
    with np.errstate(all="ignore"): med = np.nanmedian(R, axis=0)
    a = m.angle_min + np.arange(n) * m.angle_increment + math.pi; x, y = -0.017 + med * np.cos(a), med * np.sin(a)
    st = P[w]; od = [math.degrees(yaw(o.pose.pose.orientation)) for o in O[w]]
    print(f"== {w[2]} 스캔 {len(R)}장, AMCL ({np.median([s.pose.x for s in st]):.3f}, {np.median([s.pose.y for s in st]):.3f}, {math.degrees(np.median([s.pose.theta for s in st])):.2f}도), 바퀴 각도 {np.median(od):.2f} (움직임 {np.ptp(od):.2f})")
    for name, deg in (("앞", 0), ("왼쪽", 90), ("뒤", 180), ("오른쪽", 270)):
        d = math.radians(deg); u = x * math.cos(d) + y * math.sin(d); v = -x * math.sin(d) + y * math.cos(d)
        ok = np.isfinite(u) & (u > .085) & (u < .8) & (np.abs(v) < .25)
        if ok.sum() < 30: continue
        U, V = u[ok], v[ok]; b = fit(U, V)
        if b is None or b.sum() < 40: continue
        k, c = np.polyfit(V[b], U[b], 1); res = (U[b] - k * V[b] - c).std() * 1000
        print(f"  {name} 벽 {c * 100:5.1f} cm, 몸이 벽보다 반시계로 {math.degrees(math.atan(k)):+.2f}도 (점 {b.sum()}, 폭 {np.ptp(V[b]) * 100:.0f} cm, 흩어짐 {res:.1f} mm)")
