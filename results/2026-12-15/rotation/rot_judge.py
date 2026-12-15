"""실물 bag에서 회전 전용 단계(RotationShim) → MPPI 넘김 품질을 다리마다 잰다.

쓰기:
  python3 rot_judge.py <bag 폴더> --leg 이름,종류,t0,t1[,gx,gy] ... [--legs legs.csv] [--out 폴더]
  종류: turn(A3g nav_goal) | o_exit(RPP 고정 길, 벽 틈 · 줄 넘침만)
  gx,gy: 목표 자리(없으면 다리 안 마지막 /plan 끝점).
자세: map 기준 = tf(map→odom) × tf(odom→base_footprint), 받은 시각 기준.
몸 · 서쪽 벽은 measure_o_exit.py(429f0468)와 같다.
"""
import argparse
import bisect
import csv
import glob
import math
import os
import shutil
import subprocess
import sys
import tempfile

# 판정 값(지시서 정의 그대로)
W_ROT = 0.05        # 회전으로 보는 |angular.z|
V_ZERO = 0.005      # 직진 없음으로 보는 |linear.x|
LOOK = 0.15         # 경로 방향 앞보기 거리
OVER_WIN = 3.0      # 넘침 보는 시간
WOB_DEG = 5.0       # 흔들림 극값 최소 크기
EXT_DELTA = 1.0     # 극값 확정에 필요한 되돌림(도, 잡음 거름)
NEAR_GOAL = 0.15    # 흔들림 · 되넘김을 끊는 목표 거리
STILL_GOAL = 0.05   # 멈칫을 끊는 목표 거리
STILL_V, STILL_W = 0.01, 0.05
HES_S, STOP_S, REROT_S = 0.5, 10.0, 0.3

FOOT = [(0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
        (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042), (-0.049, -0.049),
        (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031), (0.040, -0.021)]
WEST_X = 0.0
LINE_X, LINE_Y = 0.20, (0.665, 0.80)
LINE_WOB = 0.01


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def body_min_x(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return min(x + c * px - s * py for px, py in FOOT)


# ---- bag 읽기 ----
def _unzip(bag):
    """.mcap.zst면 임시 폴더에 풀어 그 폴더를 준다(원본은 그대로)."""
    zs = sorted(glob.glob(os.path.join(bag, '*.mcap.zst')))
    if not zs:
        return bag, None
    tmp = tempfile.mkdtemp(prefix='rot_judge_')
    for z in zs:
        subprocess.run(['zstd', '-dqf', z, '-o', os.path.join(tmp, os.path.basename(z)[:-4])], check=True)
    meta = os.path.join(bag, 'metadata.yaml')
    if os.path.exists(meta):
        with open(meta) as f, open(os.path.join(tmp, 'metadata.yaml'), 'w') as g:
            g.write(f.read().replace('.mcap.zst', '.mcap'))
    return tmp, tmp


def load_bag(bag, t_lo=0.0, t_hi=float('inf')):
    """cmd · odom · 자세 · plan을 시각 순 목록으로 읽는다."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    uri, tmp = _unzip(bag)
    try:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        ns = next(n[:-len('/cmd_vel')] for n in types if n.endswith('/cmd_vel'))
        want = {f'{ns}/cmd_vel', f'{ns}/odom', f'{ns}/tf', f'{ns}/plan'}
        r.set_filter(rosbag2_py.StorageFilter(topics=sorted(want & set(types))))
        cls = {k: get_message(types[k]) for k in want & set(types)}
        d = {'cmd': [], 'odom': [], 'pose': [], 'plans': []}
        m2o = None
        while r.has_next():
            topic, data, t = r.read_next()
            ts = t / 1e9
            if ts < t_lo or ts > t_hi:
                continue
            m = deserialize_message(data, cls[topic])
            if topic.endswith('/cmd_vel'):
                d['cmd'].append((ts, m.linear.x, m.angular.z))
            elif topic.endswith('/odom'):
                tw = m.twist.twist
                d['odom'].append((ts, tw.linear.x, tw.angular.z))
            elif topic.endswith('/plan'):
                pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
                if pts:
                    d['plans'].append((ts, pts))
            else:
                for tr in m.transforms:
                    q, p = tr.transform.rotation, tr.transform.translation
                    if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                        m2o = (p.x, p.y, yaw_of(q))
                    elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_footprint' and m2o:
                        a, b, th = m2o
                        c, s = math.cos(th), math.sin(th)
                        d['pose'].append((ts, a + c * p.x - s * p.y, b + s * p.x + c * p.y,
                                          wrap(th + yaw_of(q))))
        return d
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


# ---- 계산 ----
def psi_of(path, x, y):
    """가장 가까운 점에서 경로를 따라 LOOK 앞 점으로 가는 방향."""
    i = min(range(len(path)), key=lambda k: (path[k][0] - x) ** 2 + (path[k][1] - y) ** 2)
    px, py = path[i]
    acc, tgt = 0.0, path[-1]
    for j in range(i, len(path) - 1):
        (ax, ay), (bx, by) = path[j], path[j + 1]
        seg = math.hypot(bx - ax, by - ay)
        if seg > 0 and acc + seg >= LOOK:
            f = (LOOK - acc) / seg
            tgt = (ax + f * (bx - ax), ay + f * (by - ay))
            break
        acc += seg
    if math.hypot(tgt[0] - px, tgt[1] - py) < 1e-6:
        if len(path) < 2:
            return None
        (ax, ay), (bx, by) = path[-2], path[-1]
        return math.atan2(by - ay, bx - ax)
    return math.atan2(tgt[1] - py, tgt[0] - px)


class Leg:
    def __init__(self, data, name, kind, t0, t1, goal=None):
        self.name, self.kind, self.t0, self.t1, self.goal = name, kind, t0, t1, goal
        sel = lambda rows: [r for r in rows if t0 <= r[0] <= t1]
        self.cmd, self.odom, self.pose = sel(data['cmd']), sel(data['odom']), sel(data['pose'])
        self.plans = sel(data['plans'])
        self.plan_t = [p[0] for p in self.plans]
        self.pose_t = [p[0] for p in self.pose]

    def plan_at(self, t):
        i = bisect.bisect_right(self.plan_t, t) - 1
        return self.plans[i][1] if i >= 0 else None

    def pose_at(self, t):
        i = bisect.bisect_right(self.pose_t, t) - 1
        return self.pose[i] if i >= 0 else None

    def goal_dist(self, t, x, y):
        g = self.goal
        if g is None:
            pl = self.plan_at(t)
            if pl is None:
                return float('inf')
            g = pl[-1]
        return math.hypot(g[0] - x, g[1] - y)

    def first_near(self, t_from, r):
        """t_from 뒤 처음으로 목표 r 안에 든 자세 시각(없으면 t1)."""
        for ts, x, y, _ in self.pose:
            if ts >= t_from and self.goal_dist(ts, x, y) <= r:
                return ts
        return self.t1

    def err(self, ts, x, y, th):
        pl = self.plan_at(ts)
        if pl is None:
            return None
        ps = psi_of(pl, x, y)
        return None if ps is None else (wrap(th - ps), ps)


def runs(rows, pred, t_end):
    """pred가 참인 연속 구간 [시작, 끝난 표본 시각(없으면 t_end)] 목록."""
    out, s = [], None
    for r in rows:
        if r[0] > t_end:
            break
        if pred(r):
            if s is None:
                s = r[0]
        elif s is not None:
            out.append((s, r[0]))
            s = None
    if s is not None:
        out.append((s, t_end))
    return out


def extrema(vals):
    """되돌림 EXT_DELTA로 확정된 안쪽 극값(창 양 끝 값은 빼고)."""
    out = []
    if not vals:
        return out
    mx = mn = vals[0]
    imx = imn = 0
    look = None
    for i, v in enumerate(vals[1:], 1):
        if v > mx:
            mx, imx = v, i
        if v < mn:
            mn, imn = v, i
        if look in (None, 'max') and v < mx - EXT_DELTA:
            if imx > 0:
                out.append(mx)
            look, mn, imn = 'min', v, i
        elif look in (None, 'min') and v > mn + EXT_DELTA:
            if imn > 0:
                out.append(mn)
            look, mx, imx = 'max', v, i
    return out


def judge(leg):
    r = {'name': leg.name, 'kind': leg.kind, 't0': leg.t0, 't1': leg.t1,
         'dur_s': leg.t1 - leg.t0}
    # 멈칫 · 10 s 정지(두 종류 공통)
    mv = next((o[0] for o in leg.odom if abs(o[1]) > STILL_V or abs(o[2]) > STILL_W), None)
    if mv is None:
        r.update(hes_n=0, hes_max_s=0.0, hes_at='', stop10_n=0, note_move='움직임 없음')
    else:
        t_end = leg.first_near(mv, STILL_GOAL)
        st = [(a, b) for a, b in runs([o for o in leg.odom if o[0] >= mv],
                                      lambda o: abs(o[1]) < STILL_V and abs(o[2]) < STILL_W, t_end)]
        hes = [(a, b) for a, b in st if b - a > HES_S]
        r.update(hes_n=len(hes), hes_max_s=max((b - a for a, b in hes), default=0.0),
                 hes_at=' '.join(f'+{a - leg.t0:.1f}({b - a:.1f})' for a, b in hes),
                 stop10_n=sum(1 for a, b in st if b - a > STOP_S))
    if leg.kind == 'o_exit':
        return _o_exit(leg, r)
    return _turn(leg, r)


def _turn(leg, r):
    tv = next((c[0] for c in leg.cmd if c[1] > V_ZERO), None)
    tr = next((c[0] for c in leg.cmd if abs(c[2]) > W_ROT and abs(c[1]) < V_ZERO), None)
    rot = tr is not None and (tv is None or tr < tv)
    r['rot'] = '있음' if rot else '회전 없음'
    r['rot_start'] = tr - leg.t0 if rot else ''
    r['handover'] = tv - leg.t0 if tv is not None else ''
    if rot:
        ws = [c[2] for c in leg.cmd if tr <= c[0] < (tv if tv is not None else leg.t1 + 1)]
        d = 1 if sum(ws) > 0 else -1
        r['rot_dir'] = '+' if d > 0 else '-'
        r['rot_s'] = (tv if tv is not None else leg.t1) - tr
    else:
        d = None
        r['rot_dir'], r['rot_s'] = '', ''
    for k in ('yaw_h_deg', 'psi_h_deg', 'over_deg', 'over_at', 'wob_n', 'wob_max_deg', 'rerot_n'):
        r[k] = ''
    if tv is None:
        return r
    p = leg.pose_at(tv)
    if p is not None:
        e = leg.err(tv, *p[1:])  # 계획은 넘김 시각 기준
        r['yaw_h_deg'] = math.degrees(p[3])
        if e:
            r['psi_h_deg'] = math.degrees(e[1])
    # 넘침: 넘김부터 3 s
    if d is not None:
        best, at = 0.0, ''
        for p in leg.pose:
            if tv <= p[0] <= min(tv + OVER_WIN, leg.t1):
                e = leg.err(*p)
                if e and d * e[0] > best:
                    best, at = d * e[0], p[0] - leg.t0
        r['over_deg'], r['over_at'] = math.degrees(best), at
    # 흔들림: 넘김부터 다리 끝 또는 목표 0.15 m
    t_near = leg.first_near(tv, NEAR_GOAL)
    es = []
    for p in leg.pose:
        if tv <= p[0] <= t_near:
            e = leg.err(*p)
            if e:
                es.append(math.degrees(e[0]))
    ex = extrema(es)
    pairs = [(a, b) for a, b in zip(ex, ex[1:]) if a * b < 0 and abs(a) >= WOB_DEG and abs(b) >= WOB_DEG]
    r['wob_n'] = len(pairs)
    r['wob_max_deg'] = max((max(abs(a), abs(b)) for a, b in pairs), default=0.0)
    # 되넘김: 넘김 뒤, 목표 0.15 m 밖에서 제자리 회전 0.3 s 넘게
    rr = runs([c for c in leg.cmd if c[0] > tv],
              lambda c: abs(c[1]) < V_ZERO and abs(c[2]) > W_ROT, t_near)
    rr = [(a, b) for a, b in rr if b - a > REROT_S]
    r['rerot_n'] = len(rr)
    r['rerot_at'] = ' '.join(f'+{a - leg.t0:.1f}({b - a:.1f})' for a, b in rr)
    return r


def _o_exit(leg, r):
    r['rot'] = '해당 없음'
    g, at = float('inf'), None
    west = east = -float('inf')
    for ts, x, y, th in leg.pose:
        bx = body_min_x(x, y, th) - WEST_X
        if bx < g:
            g, at = bx, (x, th)
        if LINE_Y[0] <= y <= LINE_Y[1]:
            west, east = max(west, LINE_X - x), max(east, x - LINE_X)
    if at is not None:
        r['gap_cm'], r['gap_x'], r['gap_th_deg'] = g * 100, at[0], math.degrees(at[1])
    if west > -float('inf'):
        r['line_west_cm'] = max(0.0, west) * 100
        r['line_east_cm'] = max(0.0, east) * 100
        r['line_wob'] = 'yes' if west > LINE_WOB and east > LINE_WOB else 'no'
    return r


COLS = ['name', 'kind', 't0', 't1', 'dur_s', 'rot', 'rot_start', 'rot_s', 'rot_dir', 'handover',
        'yaw_h_deg', 'psi_h_deg', 'over_deg', 'over_at', 'wob_n', 'wob_max_deg',
        'hes_n', 'hes_max_s', 'hes_at', 'stop10_n', 'rerot_n', 'rerot_at',
        'gap_cm', 'gap_x', 'gap_th_deg', 'line_west_cm', 'line_east_cm', 'line_wob']


def fmt(v, nd=2):
    if isinstance(v, float):
        return f'{v:.3f}' if abs(v) > 1e6 else f'{v:.{nd}f}'
    return '' if v is None else str(v)


def text_line(r):
    s = f"{r['name']} [{r['kind']}] 시간 {r['dur_s']:.1f} s | 멈칫 {r['hes_n']}번"
    if r['hes_n']:
        s += f" (최장 {r['hes_max_s']:.1f} s, {r['hes_at']})"
    s += f" | 10 s 정지 {r['stop10_n']}번"
    if r['kind'] == 'o_exit':
        s += ' | 넘김 해당 없음'
        if 'gap_cm' in r:
            s += f" | 서쪽 벽 틈 {r['gap_cm']:.1f} cm (중심 x {r['gap_x']:.3f}, {r['gap_th_deg']:+.0f}°)"
        if 'line_west_cm' in r:
            s += (f" | 줄 넘침 서 {r['line_west_cm']:.1f} / 동 {r['line_east_cm']:.1f} cm"
                  f", 흔들림 {r['line_wob']}")
        return s
    if r['rot'] != '있음':
        s += ' | 회전 없음'
    else:
        s += f" | 회전 +{r['rot_start']:.2f} s부터 {r['rot_s']:.2f} s, 방향 {r['rot_dir']}"
    if r['handover'] != '':
        s += f" | 넘김 +{r['handover']:.2f} s"
        if r['yaw_h_deg'] != '':
            s += f" yaw {r['yaw_h_deg']:+.1f}°"
        if r['psi_h_deg'] != '':
            s += f" ψ {r['psi_h_deg']:+.1f}°"
        if r['over_deg'] != '':
            s += f" | 넘침 {r['over_deg']:.1f}°" + (f" (+{r['over_at']:.2f} s)" if r['over_at'] != '' else '')
        s += f" | 흔들림 {r['wob_n']}번 (최대 {r['wob_max_deg']:.1f}°) | 되넘김 {r['rerot_n']}번"
        if r['rerot_n']:
            s += f" ({r['rerot_at']})"
    else:
        s += ' | 넘김 없음(앞으로 안 감)'
    return s


def parse_leg(s):
    f = [x.strip() for x in s.split(',')]
    goal = (float(f[4]), float(f[5])) if len(f) >= 6 and f[4] else None
    if f[1] not in ('turn', 'o_exit'):
        raise ValueError(f'종류는 turn | o_exit: {s}')
    return f[0], f[1], float(f[2]), float(f[3]), goal


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--leg', action='append', default=[])
    ap.add_argument('--legs', help='csv: 이름,종류,t0,t1[,gx,gy] (# 줄은 주석)')
    ap.add_argument('--out', default='.')
    a = ap.parse_args(argv)
    specs = list(a.leg)
    if a.legs:
        specs += [ln.strip() for ln in open(a.legs) if ln.strip() and not ln.lstrip().startswith('#')]
    legs = [parse_leg(s) for s in specs]
    if not legs:
        sys.exit('다리가 없다')
    data = load_bag(a.bag, min(l[2] for l in legs) - 5, max(l[3] for l in legs) + 5)
    rows = [judge(Leg(data, *l)) for l in legs]
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'rot_summary.csv'), 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(COLS)
        for r in rows:
            w.writerow([fmt(r.get(c, ''), 3 if c == 'gap_x' else 2) for c in COLS])
    lines = [text_line(r) for r in rows]
    with open(os.path.join(a.out, 'rot_summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return rows


if __name__ == '__main__':
    main()
