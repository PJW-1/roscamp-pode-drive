"""O 출발 다리마다(3단계 4 · 3대 다시 1 · 5단계 1): 출발 직전 정지 때 AMCL 자세와 지도 맞음, 다리 동안 AMCL 북쪽 치우침,
odom과 AMCL의 회전 차(map->odom 각 변화), 명령 · 실제 각속도."""
import json, math, sys, time
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAGS = '/home/ane/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/robot'
RECS = '/home/ane/iponic_runs/transport_cleaner'
img = np.array(Image.open('/home/ane/real_1214/step3r/maps/arena_v7_fine.pgm'))
occ = img < 0.35 * 255
H = occ.shape[0]; RES = 0.01; OX = OY = -0.15
dist = distance_transform_edt(~occ) * RES  # 칸마다 가장 가까운 점유 칸까지(m)


def match(pts, x, y, th):
    c, s = math.cos(th), math.sin(th)
    mx = x + c * pts[:, 0] - s * pts[:, 1]; my = y + s * pts[:, 0] + c * pts[:, 1]
    i = ((mx - OX) / RES).astype(int); j = H - 1 - ((my - OY) / RES).astype(int)
    ok = (i >= 0) & (i < occ.shape[1]) & (j >= 0) & (j < H)
    d = np.full(len(pts), 1.0); d[ok] = dist[j[ok], i[ok]]
    return float(np.mean(d < 0.02)), float(np.median(d))


def scan_pts(m):
    a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
    r = np.array(m.ranges)
    ok = np.isfinite(r) & (r > 0.07) & (r < 1.2)
    # rplidar_link은 base_link에서 (-0.017, 0) 뒤, 180° 돌아 있음
    return np.stack([-r[ok] * np.cos(a[ok]) - 0.017, -r[ok] * np.sin(a[ok])], axis=1)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def departures(tag):
    rows = [d for d in (json.loads(l) for l in open(f'{RECS}/fleet_{tag}.jsonl')) if 't' in d]
    out = []
    for d in rows:
        if d.get('out') == 'EventOut' and d.get('code') == 'DOCKED' and 'OUTBOUND' in str(d.get('detail')):
            st = next(e for e in rows if e['t'] > d['t'] and e.get('out') == 'MoveOrderCmd' and e.get('robot') == d['robot'])
            out.append((d['robot'], st['t'], d['detail'].split(': ', 1)[1]))
    return out


def leg(tag, rob, t0, dock):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{BAGS}/{tag}_{rob}', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/{n}' for n in ('amcl_pose', 'scan', 'tf', 'odom', 'cmd_vel', 'state')]))
    rest_amcl = rest_scan = rest_state = None; amcl_leg = []; mo = []; od = []; cmdw = []
    while r.has_next():
        topic, data, t = r.read_next(); ts = t / 1e9
        if ts > t0 + 7: continue
        n = topic.rsplit('/', 1)[1]
        if ts < t0 - 4 and n not in ('amcl_pose', 'state'): continue
        m = deserialize_message(data, get_message(types[topic]))
        if n == 'amcl_pose':
            p = m.pose.pose; v = (p.position.x, p.position.y, yaw(p.orientation))
            if ts < t0: rest_amcl = v
            else: amcl_leg.append((ts, v))
        elif n == 'scan' and ts < t0:
            rest_scan = m
        elif n == 'state' and ts < t0:
            rest_state = (m.pose.x, m.pose.y, m.pose.theta)
        elif n == 'tf':
            for tr in m.transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    mo.append((ts, yaw(tr.transform.rotation)))
        elif n == 'odom' and ts >= t0:
            od.append((ts, m.twist.twist.angular.z, yaw(m.pose.pose.orientation)))
        elif n == 'cmd_vel' and ts >= t0:
            cmdw.append(m.angular.z)
    pts = scan_pts(rest_scan)
    x, y, th = rest_state
    f0, med0 = match(pts, x, y, th)
    best = max(((match(pts, x + dx / 100, y + dy / 100, th + math.radians(dt))[0], dx, dy, dt)
                for dx in range(-10, 11, 2) for dy in range(-10, 11, 2) for dt in range(-12, 13, 3)))
    ymax = max(v[1] for _, v in amcl_leg[:8])
    mo_leg = [a for ts, a in mo if t0 <= ts <= t0 + 6]
    dmo = math.degrees(mo_leg[-1] - mo_leg[0]) if mo_leg else float('nan')
    odyaw = [a for _, _, a in od if _ <= t0 + 6]
    turn = math.degrees(math.atan2(math.sin(odyaw[-1] - odyaw[0]), math.cos(odyaw[-1] - odyaw[0]))) if odyaw else float('nan')
    print(f'{tag:11s} {rob} {time.strftime("%H:%M:%S", time.localtime(t0))} | 도킹 {dock:28s} | 정지 state ({x:.3f},{y:.3f},{math.degrees(th):+4.0f}°) '
          f'지도 맞음 {f0 * 100:3.0f} % · 가운데 {med0 * 100:3.1f} cm | 가장 맞는 옮김 dx {best[1]:+d} dy {best[2]:+d} cm dθ {best[3]:+d}° ({best[0] * 100:3.0f} %) '
          f'| 출발 2 s AMCL y 최대 {ymax:.3f} | 6 s 동안 odom 회전 {turn:+4.0f}° · map->odom 각 {dmo:+4.1f}° | 명령 |w| 최대 {max(map(abs, cmdw)):.2f}')
    c, s_ = math.cos(th), math.sin(th)
    mx = x + c * pts[:, 0] - s_ * pts[:, 1]; my = y + s_ * pts[:, 0] + c * pts[:, 1]
    i = ((mx - OX) / RES).astype(int); j = H - 1 - ((my - OY) / RES).astype(int)
    ok = (i >= 0) & (i < occ.shape[1]) & (j >= 0) & (j < H)
    bad = {}
    for k in np.nonzero(ok)[0]:
        if dist[j[k], i[k]] > 0.04:
            key = (round(mx[k] / 0.05) * 0.05, round(my[k] / 0.05) * 0.05)
            bad[key] = bad.get(key, 0) + 1
    top = sorted(bad.items(), key=lambda kv: -kv[1])[:6]
    print('    지도에서 4 cm 넘게 떨어진 점(5 cm 칸, 수):', ', '.join(f'({a:.2f},{b:.2f}) {n}' for (a, b), n in top), f'| 전체 {len(pts)}점')


for tag in sys.argv[1:]:
    for rob, t0, dock in departures(tag):
        leg(tag, rob, t0, dock)
