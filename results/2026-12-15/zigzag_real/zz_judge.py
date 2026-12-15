#!/usr/bin/env python3
"""지그재그 실물 판(12-15) 셈. 기준 README.md 3절. 읽기만 하고 out/에 쓴다.

  python3 zz_judge.py robot/1215_zz2 runs/legs_1215_zz2.csv runs/run_1215_zz2.log robot/launch_1215_zz2.log

판정 다리는 이름에 _e1 · _oin이 없는 다리다. 다리 창은 PC 시각이라, 같은 판 로그의
"시계 차이(로봇 − PC, s)" 값을 더해 로봇 시각(bag 받은 시각 · launch 로그)으로 옮긴다.
자세는 rotation/rot_judge.py load_bag과 같다: tf(map→odom) × tf(odom→base_footprint).
장애물 자리는 ../zigzag_gz/zigzag.yaml 값(사용자가 그 자리에 두었다고 본 값, 재지 않음)이라
몸 여유는 기록만 한다.
"""
import csv
import math
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rotation'))
from rot_judge import FOOT, load_bag  # noqa: E402

GOAL = (1.645, 0.55)
ARRIVE_M = 0.10
STOP_S, STOP_M = 10.0, 0.05
CFG = os.path.join(HERE, '..', 'zigzag_gz', 'zigzag.yaml')
OUT = os.path.join(HERE, 'out')


def obstacles():
    cfg = yaml.safe_load(open(CFG))
    out = []
    for name in cfg['scenarios']['z_slalom']:
        m = cfg['movers'][name]
        x, y = m['path'][0]
        out.append((name, m['shape'], x, y, m['size']))
    return out


def body(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOT]


def _seg_point(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def gap(poly, ob):
    """몸 다각형과 장애물(상자 · 원기둥)의 거리. 겹치면 0."""
    _, shape, ox, oy, size = ob
    if shape == 'cylinder':
        r = size[0]
        d = min(_seg_point((ox, oy), poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
        inside = _inside((ox, oy), poly)
        return 0.0 if inside else max(0.0, d - r)
    hx, hy = size[0] / 2, size[1] / 2
    box = [(ox - hx, oy - hy), (ox + hx, oy - hy), (ox + hx, oy + hy), (ox - hx, oy + hy)]
    if any(_inside(p, box) for p in poly) or any(_inside(p, poly) for p in box):
        return 0.0
    return min(min(_seg_point(p, box[i], box[(i + 1) % 4]) for p in poly for i in range(4)),
               min(_seg_point(p, poly[i], poly[(i + 1) % len(poly)]) for p in box for i in range(len(poly))))


def _inside(p, poly):
    x, y = p
    n, ins = len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            ins = not ins
    return ins


def stops(poses):
    """10 s 동안 0.05 m보다 덜 움직인 사건 수(겹치지 않게 센다)와 각 사건의 시작 자리."""
    ev, i, n = [], 0, len(poses)
    while i < n:
        t0, x0, y0, _ = poses[i]
        j = i
        while j < n and poses[j][0] - t0 < STOP_S:
            j += 1
        if j >= n:
            break
        seg = poses[i:j + 1]
        if max(math.hypot(p[1] - x0, p[2] - y0) for p in seg) < STOP_M:
            ev.append((t0, x0, y0))
            k = j
            while k < n and math.hypot(poses[k][1] - x0, poses[k][2] - y0) < STOP_M:
                k += 1
            i = k
        else:
            i += 1
    return ev


def offsets(run_log):
    """판 번호 → 시계 차이(로봇 − PC)."""
    out, cur = {}, None
    for line in open(run_log):
        m = re.search(r'== 판 (\d+):', line)
        if m:
            cur = int(m.group(1))
        m = re.search(r'시계 차이\(로봇 − PC, s\): (-?[\d.]+)', line)
        if m and cur is not None:
            out[cur] = float(m.group(1))
    return out


def detours(launch_log, lo, hi):
    n = 0
    for line in open(launch_log, errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: detour on', line)
        if m and lo <= float(m.group(1)) <= hi:
            n += 1
    return n


def ctl_events(launch_log, lo, hi):
    ev = {'progress': 0, 'optimizer': 0}
    for line in open(launch_log, errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\] \[pode2\.controller_server\]: (.*)', line)
        if not m or not lo <= float(m.group(1)) <= hi:
            continue
        if 'Failed to make progress' in m.group(2):
            ev['progress'] += 1
        elif 'Optimizer fail' in m.group(2):
            ev['optimizer'] += 1
    return ev


def main(bag, legs_csv, run_log, launch_log):
    obs = obstacles()
    off = offsets(run_log)
    rows = [r for r in csv.reader(open(legs_csv)) if r and not re.search(r'_(e1|oin)$', r[0])]
    data = load_bag(bag)
    poses_all = data['pose']
    os.makedirs(OUT, exist_ok=True)
    res = []
    for r in rows:
        name, status = r[0], r[6]
        n = int(re.search(r'_r(\d+)$', name).group(1))
        t0, t1 = float(r[3]) + off[n], float(r[4]) + off[n]
        poses = [p for p in poses_all if t0 <= p[0] <= t1]
        end = poses[-1]
        dist = math.hypot(end[1] - GOAL[0], end[2] - GOAL[1])
        clear = {o[0]: min(gap(body(x, y, th), o) for _, x, y, th in poses) for o in obs}
        st = stops(poses)
        g = {'name': name, 'run': n, 'status': status, 'secs': float(r[5]), 'end': end[1:],
             'dist': dist, 'max_x': max(p[1] for p in poses), 'clear': clear, 'stops': st,
             'detour': detours(launch_log, t0, t1), 'ctl': ctl_events(launch_log, t0, t1),
             'poses': poses, 'off': off[n]}
        g['zigzag'] = (status == 'SUCCEEDED' and dist <= ARRIVE_M and not st and g['detour'] == 0)
        res.append(g)
    write(res, obs)
    plot(res, obs)
    return res


def write(res, obs):
    lines = ['# 지그재그 실물 판 다리별 셈 (zz_judge.py, 기준 ../README.md 3절)', '',
             '접촉은 사용자 눈 확인이라 이 표에 없다. 몸 여유는 yaml 자리 기준(재지 않음), 기록만.', '',
             '| 판 | Nav2 결과 | 시간 s | 끝 자리 (x, y, 방향°) | M_E까지 m | 가장 동쪽 x | 10 s 멈춤 | 우회 켬 '
             '| 진행 실패 · 최적화 실패 | 몸 여유 m (카트 · 서 있는 로봇 · 캔) | 지그재그 통과 |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for g in res:
        x, y, th = g['end']
        c = g['clear']
        lines.append(
            f"| {g['run']} | {g['status']} | {g['secs']:.1f} | ({x:.3f}, {y:.3f}, {math.degrees(th):.0f}) "
            f"| {g['dist']:.3f} | {g['max_x']:.3f} | {len(g['stops'])} | {g['detour']} "
            f"| {g['ctl']['progress']} · {g['ctl']['optimizer']} "
            f"| {c['zz_cart']:.3f} · {c['zz_pode']:.3f} · {c['zz_cans']:.3f} | {'예' if g['zigzag'] else '아니오'} |")
    lines += ['', '10 s 멈춤 사건(판, 다리 시작에서 초, 자리):']
    for g in res:
        t_start = g['poses'][0][0]
        for t, x, y in g['stops']:
            lines.append(f"- 판 {g['run']}: +{t - t_start:.1f} s, ({x:.3f}, {y:.3f})")
    open(os.path.join(OUT, 'legs.md'), 'w').write('\n'.join(lines) + '\n')
    with open(os.path.join(OUT, 'legs.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run', 'status', 'secs', 'end_x', 'end_y', 'end_yaw_deg', 'dist_goal_m', 'max_x', 'stops_10s',
                    'detour_on', 'progress_fail', 'optimizer_fail', 'clear_cart', 'clear_pode', 'clear_cans',
                    'clock_offset_s', 'zigzag'])
        for g in res:
            x, y, th = g['end']
            c = g['clear']
            w.writerow([g['run'], g['status'], g['secs'], f'{x:.3f}', f'{y:.3f}', f'{math.degrees(th):.1f}',
                        f"{g['dist']:.3f}", f"{g['max_x']:.3f}", len(g['stops']), g['detour'],
                        g['ctl']['progress'], g['ctl']['optimizer'], f"{c['zz_cart']:.3f}",
                        f"{c['zz_pode']:.3f}", f"{c['zz_cans']:.3f}", g['off'], int(g['zigzag'])])


def plot(res, obs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle
    for fam in ('Noto Sans CJK KR', 'Noto Sans CJK JP', 'Noto Sans CJK HK', 'NanumGothic'):
        try:
            from matplotlib import font_manager
            font_manager.findfont(fam, fallback_to_default=False)
            plt.rcParams['font.family'] = fam
            break
        except Exception:
            continue
    pgm = os.path.join(HERE, '..', '..', '..', 'sim', 'fleet_gz_sim', 'maps', 'arena_v7_fine.pgm')
    import numpy as np
    with open(pgm, 'rb') as f:
        f.readline()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)
    res_m, ox, oy = 0.01, -0.15, -0.15
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.imshow(img, cmap='gray', origin='upper', extent=(ox, ox + w * res_m, oy, oy + h * res_m), vmin=0, vmax=255)
    ax.axhspan(0.404, 0.754, xmin=0, xmax=1, color='tab:blue', alpha=0.06, label='통로 띠 (y 0.404 ~ 0.754)')
    for name, shape, x, y, size in obs:
        if shape == 'box':
            ax.add_patch(Rectangle((x - size[0] / 2, y - size[1] / 2), size[0], size[1], color='tab:red', alpha=0.6))
        else:
            ax.add_patch(Circle((x, y), size[0], color='tab:red', alpha=0.6))
        ax.annotate({'zz_cart': '카트', 'zz_pode': '서 있는 로봇', 'zz_cans': '캔 두 개'}[name], (x, y),
                    textcoords='offset points', xytext=(0, 12), ha='center', fontsize=9)
    colors = ['tab:green', 'tab:orange', 'tab:purple', 'tab:brown']
    for g, col in zip(res, colors):
        xs = [p[1] for p in g['poses']]
        ys = [p[2] for p in g['poses']]
        ax.plot(xs, ys, color=col, lw=1.5, label=f"판 {g['run']} ({g['status']})")
        x, y, th = g['end']
        ax.add_patch(Polygon(body(x, y, th), closed=True, fill=False, ec=col, lw=1.5))
        for _, sx, sy in g['stops']:
            ax.plot(sx, sy, 'x', color=col, ms=8)
    ax.plot(0.49, 0.625, 'k^', label='O_IN')
    ax.plot(*GOAL, 'k*', ms=12, label='M_E')
    ax.set_xlim(0.3, 1.8)
    ax.set_ylim(0.3, 0.85)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m, 동쪽)')
    ax.set_ylabel('y (m, 북쪽)')
    ax.set_title('지그재그 실물 판 12-15 pode2 A3g, 우회 끔: 판정 다리 궤적(bag tf), x = 10 s 멈춤, 장애물은 yaml 자리')
    ax.legend(loc='lower right', fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'scene.png'), dpi=130)


if __name__ == '__main__':
    main(*sys.argv[1:5])
