import csv, math, sys, bisect
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path
def rows(p): return [{k: float(v) for k, v in r.items() if v not in ('', 'nan')} for r in csv.DictReader(open(p))]
def plans(bag, t0, t1):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/pode2/plan']))
    out = []
    while r.has_next():
        _, d, t = r.read_next(); t /= 1e9
        if t0 - 1 <= t <= t1: out.append((t, [(q.pose.position.x, q.pose.position.y) for q in deserialize_message(d, Path).poses]))
        if t > t1: break
    return out
def dist_to_path(x, y, P):
    best = (1e9, 0)
    for i in range(len(P) - 1):
        (ax, ay), (bx, by) = P[i], P[i + 1]
        dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy or 1e-12
        u = max(0, min(1, ((x - ax) * dx + (y - ay) * dy) / L2))
        px, py = ax + u * dx, ay + u * dy; d = math.hypot(x - px, y - py)
        if d < best[0]:
            side = 1 if dx * (y - ay) - dy * (x - ax) > 0 else -1
            best = (d, side * d, math.atan2(dy, dx))
    return best
def leg(name, bag, mot, t0, t1):
    cv = [r for r in rows(f'{mot}/cmd_vel.csv') if t0 <= r['t'] <= t1]
    am = [r for r in rows(f'{mot}/amcl.csv') if t0 <= r['t'] <= t1]
    od = [r for r in rows(f'{mot}/odom.csv') if t0 <= r['t'] <= t1]
    pl = plans(bag, t0, t1)
    mv = [r for r in cv if r['vx'] > 0.02]
    flips = sum(1 for a, b in zip(mv, mv[1:]) if abs(a['wz']) > 0.15 and abs(b['wz']) > 0.15 and a['wz'] * b['wz'] < 0)
    slow = sum(1 for r in mv if r['vx'] < 0.06) / max(1, len(mv))
    # 경로에서 옆으로 벗어난 양(첫 계획 기준), 부호 바뀜 = 길 양쪽을 오간 횟수
    P = pl[0][1] if pl else []
    lat = [dist_to_path(r['x'], r['y'], P)[1] for r in am] if P else []
    cross = sum(1 for a, b in zip(lat, lat[1:]) if a * b < 0 and max(abs(a), abs(b)) > 0.005)
    # 오도메트리 고개 흔들림: 움직이는 동안 w 부호가 바뀐 곳의 x
    xs = []
    for a, b in zip(mv, mv[1:]):
        if abs(a['wz']) > 0.15 and abs(b['wz']) > 0.15 and a['wz'] * b['wz'] < 0:
            i = bisect.bisect_left([r['t'] for r in am], b['t']); i = min(i, len(am) - 1)
            if am: xs.append(round(am[i]['x'], 2))
    vmean = sum(r['vx'] for r in mv) / max(1, len(mv))
    print(f"{name}: {t1-t0:.1f} s, 계획 {len(pl)}개, 움직일 때 v 평균 {vmean:.3f}, v<0.06 비율 {slow:.0%}, |w|>0.15 부호 바뀜 {flips}, "
          f"옆 벗어남 최대 {max(map(abs, lat))*100 if lat else 0:.1f} cm, 길 양쪽 오감 {cross}, 부호 바뀐 x {sorted(set(xs))[:12]}")
mode = sys.argv[1]
for spec in sys.argv[2:]:
    n, bag, mot, a, b = spec.split('|'); leg(n, bag, mot, float(a), float(b))
