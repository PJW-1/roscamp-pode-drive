#!/usr/bin/env python3
"""표본 · 되풀이 결과로 판정 값과 표를 낸다.  쓰기: analyze.py <작업 폴더> <출력 폴더>"""
import csv
import glob
import os
import sys

import numpy as np

from legs import BAND

work, out = sys.argv[1:3]
d = dict(np.load(os.path.join(work, 'samples.npz')))
leg = np.char.add(np.char.add(d['bag'], '#'), d['leg'].astype(str))
straight = (d['turn'] <= 20) & (np.abs(d['w']) <= 0.3)
inband = d['d_ahead'] < BAND
rng = np.random.default_rng(0)


def boot(fn, mask, n=2000):
    """구간 단위 bootstrap 95 %"""
    names = np.unique(leg[mask])
    idx = {k: np.flatnonzero(mask & (leg == k)) for k in names}
    v = [fn(np.concatenate([idx[k] for k in rng.choice(names, len(names))])) for _ in range(n)]
    return np.nanpercentile(v, [2.5, 97.5])


def gap(i):
    """띠 안 감속량 - 띠 밖 감속량"""
    a, b = i[inband[i]], i[~inband[i]]
    return d['v'][b].mean() - d['v'][a].mean() if len(a) and len(b) else np.nan


print('== 기준 (가)(나): 곧은 표본, 명령 vx')
for g in np.unique(d['grp']):
    for nm, sel in (('곧은', d['keep'] & straight), ('전부', d['keep']),
                    ('[더함] MPPI 명령 전부', (d['v'] != 0) & (d['togo'] > 0.3))):
        m = (d['grp'] == g) & sel
        if not g.startswith('a3g') and nm.startswith('['):
            continue
        a, b = m & inband, m & ~inband
        ci = boot(gap, m)
        print(f"{g} {nm}: 띠 안 n={a.sum()} 구간={len(set(leg[a]))} vx={d['v'][a].mean():.4f} | "
              f"띠 밖 n={b.sum()} 구간={len(set(leg[b]))} vx={d['v'][b].mean():.4f} | "
              f"차이 {gap(np.flatnonzero(m)):+.4f} [{ci[0]:+.4f}, {ci[1]:+.4f}]")

edges = [0, .06, .08, .10, .125, .15, .175, .20, .25, .30, 9]
with open(os.path.join(out, 'bins.csv'), 'w', newline='') as f:
    c = csv.writer(f)
    c.writerow('묶음 거리 표본 부터_m 까지_m 표본수 구간수 명령vx_평균 명령vx_p10 odom_vx_평균 길꺾임_평균_deg wz_평균'.split())
    for g in np.unique(d['grp']):
        for col in ('d_ahead', 'd_now'):
            for nm, sel in (('곧은', d['keep'] & straight), ('전부', d['keep'])):
                for a, b in zip(edges, edges[1:]):
                    m = (d['grp'] == g) & sel & (d[col] >= a) & (d[col] < b)
                    if m.sum():
                        c.writerow([g, col, nm, a, b, m.sum(), len(set(leg[m]))] + [round(x, 4) for x in (
                            d['v'][m].mean(), np.percentile(d['v'][m], 10), d['vo'][m].mean(),
                            d['turn'][m].mean(), np.abs(d['w'][m]).mean())])

print('== [더함] 잃은 시간(0.12로 갔을 때보다, goal 0.3 m 밖, 초)')
dt = np.minimum(d['gap'], 0.2)
lost = (1 - np.clip(d['v'], 0, 0.12) / 0.12) * dt
far = d['togo'] > 0.3
kinds = [('제자리 회전 · 서 있음(vx = 0)', d['v'] == 0),
         ('가면서 도는 중(|wz| > 0.3)', (d['v'] != 0) & (np.abs(d['w']) > 0.3)),
         ('굽은 길 앞(꺾임 > 20°)', (d['v'] != 0) & (np.abs(d['w']) <= 0.3) & (d['turn'] > 20)),
         ('곧은 길 · 띠 안', (d['v'] != 0) & straight & inband),
         ('곧은 길 · 띠 밖', (d['v'] != 0) & straight & ~inband)]
for g in np.unique(d['grp']):
    m = (d['grp'] == g) & far
    print(g, '전체 %.1f s 중 잃은 %.1f s:' % (dt[m].sum(), lost[m].sum()),
          ', '.join(f'{k} {lost[m & q].sum():.1f}' for k, q in kinds),
          '| 늦은 명령(> 75 ms) %.1f %%' % (100 * (d['gap'][m] > 0.075).mean()))

print('== [더함] 로봇 중심에서 10 ~ 15 cm 옆, vx != 0, goal 0.3 m 밖 (12-14 기록의 A3g 0.101 · RPP 0.119와 견줌)')
for g in np.unique(d['grp']):
    m = (d['grp'] == g) & far & (d['v'] != 0) & (d['d_now'] >= 0.10) & (d['d_now'] < 0.15)
    t = np.abs(d['w']) > 0.3
    print(f"{g}: 전부 {d['v'][m].mean():.3f} ({m.sum()}) | |wz| <= 0.3 {d['v'][m & ~t].mean():.3f} "
          f"({(m & ~t).sum()}) | |wz| > 0.3 {d['v'][m & t].mean():.3f} ({(m & t).sum()})")

print('== 기준 (다): 되풀이 (표본수는 잡음 씨앗 수만큼 겹침: pode1 3개, pode3 1개)')
for grp in ('pode1', 'pode3'):
    files = sorted(glob.glob(os.path.join(work, f'rp_{grp}_*_[0-9].npz')))
    if not files:
        continue
    parts = [dict(np.load(f)) for f in files]
    rows = np.concatenate([p['rows'] for p in parts])
    cases = [k[4:] for k in parts[0] if k.startswith('cmd_')]
    cmd = {c: np.concatenate([p['cmd_' + c] for p in parts])[:, 0] for c in cases}
    prb = {c: np.concatenate([p['probe_' + c] for p in parts]) for c in cases}
    ok = np.all([np.isfinite(a) & (a > -9) for a in cmd.values()], axis=0)
    print(grp, '파일', len(files), '실패 수', {c: int((a == -9).sum()) for c, a in cmd.items()})
    v = d['v'][rows]
    far = d['togo'][rows] > 0.3
    st, ib, kp = straight[rows], inband[rows], d['keep'][rows]
    slow = v < 0.09
    for nm, m in (('곧은 · 띠 안', kp & st & ib), ('곧은 · 띠 밖', kp & st & ~ib),
                  ('[더함] MPPI 전부 · 띠 안', far & ib), ('[더함] MPPI 전부 · 띠 밖', far & ~ib),
                  ('[더함] 기록 vx < 0.09 · 띠 안', far & slow & ib),
                  ('[더함] 기록 vx < 0.09 · 띠 밖', far & slow & ~ib)):
        m = m & ok
        if not m.any():
            continue
        diff = []
        ids = leg[rows]
        names = np.unique(ids[m])
        for _ in range(1000):
            i = np.concatenate([np.flatnonzero(m & (ids == k)) for k in rng.choice(names, len(names))])
            diff.append((cmd['cand'][i] - cmd['now'][i]).mean())
        lo, hi = np.percentile(diff, [2.5, 97.5])
        print(f"  {nm} n={m.sum()} 구간={len(names)} 기록 {v[m].mean():.4f} | " +
              ' '.join(f'{c} {cmd[c][m].mean():.4f}' for c in cases) +
              f" | 후보-지금 {cmd['cand'][m].mean() - cmd['now'][m].mean():+.4f} [{lo:+.4f}, {hi:+.4f}]")
    r = np.corrcoef(v[ok & far], cmd['now'][ok & far])[0, 1]
    print(f'  기록과 계산(지금)의 상관 {r:.2f}')
    for c in ('now', 'cand'):
        for nm, m in (('띠 안', far & ib), ('띠 밖', far & ~ib)):
            q = prb[c][m]
            q = q[np.isfinite(q[:, :2]).all(axis=1)]
            print(f"  CostCritic {c} {nm}: 0.12로 감 {q[:, 0].mean():.3f}, 0.06로 감 {q[:, 1].mean():.3f}, "
                  f"차이 {np.mean(q[:, 0] - q[:, 1]):+.3f} (p90 {np.percentile(q[:, 0] - q[:, 1], 90):+.3f}), "
                  f"앞 길 평균 비용 {q[:, 2].mean():.0f}")

print('== [더함] 닫힌 고리 3 s (closed.py)')
for grp in ('pode1', 'pode3'):
    r = [x for f in sorted(glob.glob(os.path.join(work, f'cl_{grp}_*.csv'))) for x in csv.DictReader(open(f))]
    if r:
        a = {k: np.array([float(x[k]) for x in r]) for k in r[0] if k != 'bag'}
        print(grp, f'출발 자세 {len(r)}개, 기록 {a["rec_v"].mean():.4f} |',
              ' '.join(f"{c} {a[c + '_v'].mean():.4f}(최소 틈 중앙값 {np.median(a[c + '_dmin']):.3f} m)"
                       for c in ('now', 'cand', 'now_noself', 'cand_noself')),
              f"| 기록과의 상관 {np.corrcoef(a['rec_v'], a['now_v'])[0, 1]:.2f}")
