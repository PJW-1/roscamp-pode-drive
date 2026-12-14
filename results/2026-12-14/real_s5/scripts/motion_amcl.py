# nav_goal 다리(판 2에서 MPPI)의 움직임 · AMCL 보정 크기를 두 판에서 비교
import sys, json, bisect, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
B, R = sys.argv[1], sys.argv[2]
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def bag(path, rob):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/cmd_vel', f'/{rob}/amcl_pose', f'/{rob}/odom']))
    cv, am, od = [], [], []
    while r.has_next():
        top, data, t = r.read_next(); t *= 1e-9
        m = deserialize_message(data, get_message(types[top]))
        if top.endswith('cmd_vel'):
            tw = m.twist if hasattr(m, 'twist') else m; cv.append((t, tw.linear.x, tw.angular.z))
        else:
            p = m.pose.pose; (am if top.endswith('amcl_pose') else od).append((t, p.position.x, p.position.y, yaw(p.orientation)))
    return np.array(cv), np.array(am), np.array(od)
def modes(tag, rob):
    rows = [json.loads(l) for l in open(f'{R}/fleet_{tag}.jsonl')]
    mm = {}
    for d in rows:
        if d.get('out') == 'MoveOrderCmd' and d.get('robot') == rob:
            for i, s in enumerate(d['base'] + d.get('horizon', [])): mm[(d['goal_id'], i)] = s['mode']
    fb = [(d['t'], mm.get((d['args'][1], d['args'][2]), '?')) for d in rows if d.get('in') == 'on_move_feedback' and d['args'][0] == rob]
    return [t for t, _ in fb], [m for _, m in fb]
def rel(a, b):  # a 기준 b의 상대 자세
    dx, dy = b[0] - a[0], b[1] - a[1]; c, s = math.cos(a[2]), math.sin(a[2])
    return (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2])
def comp(a, d):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * d[0] - s * d[1], a[1] + s * d[0] + c * d[1], a[2] + d[2])
for tag in ('1214_s5_rpp2', '1214_s5_a3g'):
    for rob in ('pode1', 'pode3'):
        cv, am, od = bag(f'{B}/{tag}_{rob}', rob)
        ft, fm = modes(tag, rob)
        def mode_at(t):
            i = bisect.bisect_right(ft, t) - 1
            return fm[i] if i >= 0 and t - ft[i] < 0.6 else None
        out = []
        for want in ('nav_goal', 'follow_path'):
            sel = np.array([mode_at(t) == want for t in cv[:, 0]])
            c = cv[sel]
            if len(c) < 10: continue
            mov = (np.abs(c[:, 1]) > 0.01) | (np.abs(c[:, 2]) > 0.05)
            dw = np.abs(np.diff(c[:, 2]))[(np.diff(c[:, 0]) < 0.2)]
            w = c[:, 2]; flips = np.sum((w[1:] * w[:-1] < 0) & (np.abs(w[1:]) > 0.05) & (np.abs(w[:-1]) > 0.05))
            T = len(c) / 20
            out.append(f'{want} {T:4.0f} s v {np.mean(c[mov, 1]):.3f} |w| {np.mean(np.abs(c[mov, 2])):.2f} Δw p50 {np.median(dw):.3f} p95 {np.percentile(dw, 95):.3f} 부호 바뀜 {flips / T * 10:4.1f}/10s 멈춤 {np.sum(~mov) / 20:4.1f} s')
        # AMCL 보정: 앞 AMCL 자세 + odom 이동으로 예측한 자세와 새 AMCL 자세의 차
        ot = od[:, 0]; ex, ey = [], []
        for i in range(1, len(am)):
            j0, j1 = np.searchsorted(ot, am[i - 1, 0]), np.searchsorted(ot, am[i, 0])
            if j1 >= len(od) or am[i, 0] - am[i - 1, 0] > 3: continue
            pr = comp(am[i - 1, 1:], rel(od[j0, 1:], od[j1, 1:]))
            ex.append(math.dist(pr[:2], am[i, 1:3]) * 100); ey.append(abs((am[i, 3] - pr[2] + math.pi) % (2 * math.pi) - math.pi) * 57.3)
        print(f'{tag:13s} {rob} | ' + ' | '.join(out) + f' | AMCL 보정 {len(ex)}번 xy p50 {np.median(ex):.1f} p95 {np.percentile(ex, 95):.1f} 최대 {max(ex):.1f} cm · 각 p95 {np.percentile(ey, 95):.1f} 최대 {max(ey):.1f}°')
