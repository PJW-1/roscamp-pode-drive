#!/usr/bin/env python3
"""README 그림 둘.  쓰기: plot.py <작업 폴더> <출력 폴더>"""
import glob
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from legs import BAND
from mppi import decay

work, out = sys.argv[1:3]
INK, SOFT = '#191919', '#666666'
BLUE, ORANGE, AQUA = '#257de0', '#e8681a', '#17a398'
plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False, 'font.size': 10,
                     'axes.spines.top': False, 'axes.spines.right': False, 'text.color': INK,
                     'axes.edgecolor': '#c9c9c9', 'axes.labelcolor': SOFT, 'xtick.color': SOFT,
                     'ytick.color': SOFT, 'axes.grid': True, 'grid.color': '#ececec'})
d = dict(np.load(os.path.join(work, 'samples.npz')))
far = (d['togo'] > 0.3) & (d['v'] != 0)
a3g, rpp = np.char.startswith(d['grp'], 'a3g_pode1'), np.char.startswith(d['grp'], 'rpp')


def curve(ax, base, x, edges, color, name, mark):
    xs, ys = [], []
    for a, b in zip(edges, edges[1:]):
        m = base & (x >= a) & (x < b)
        if m.sum() >= 8:
            xs.append((a + b) / 2), ys.append(d['v'][m].mean())
    ax.plot(xs, ys, mark + '-', color=color, lw=2, ms=8, mec='white', mew=1.5, label=name)


fig, ax = plt.subplots(1, 2, figsize=(10, 3.9), sharey=True)
st = d['keep'] & (d['turn'] <= 20) & (np.abs(d['w']) <= 0.3)
e = [8, 10, 12.5, 15, 17.5, 20, 25]
curve(ax[0], st & a3g, 100 * d['d_ahead'], e, BLUE, 'A3g(MPPI) pode1', 'o')
curve(ax[0], st & rpp, 100 * d['d_ahead'], e, ORANGE, 'RPP pode1 · pode3', 's')
ax[0].axvline(100 * BAND, color=SOFT, lw=1, ls='--')
ax[0].text(100 * BAND + 0.2, 0.045, '지역 팽창 끝 15 cm', color=SOFT)
ax[0].set(title='곧은 길: 장애물 거리와 거의 무관', xlabel='앞 길 0.34 m에서 가장 가까운 장애물 (cm)',
          ylabel='명령 vx 평균 (m/s)', ylim=(0.04, 0.125))
e = [0, .1, .2, .3, .5, 1.0]
for base, c, name, mark in ((a3g, BLUE, 'A3g(MPPI) pode1', 'o'), (rpp, ORANGE, 'RPP pode1 · pode3', 's')):
    curve(ax[1], far & base, np.abs(d['w']), e, c, name, mark)
ax[1].set(title='도는 동안: MPPI만 느려짐', xlabel='명령 |wz| (rad/s), 가는 중만')
ax[0].legend(frameon=False, loc='lower left')
fig.tight_layout()
fig.savefig(os.path.join(out, 'fig1_speed.png'), dpi=130)

fig, ax = plt.subplots(1, 2, figsize=(10, 3.9))
x = np.linspace(0.0401, 0.22, 800)
for k, r, c, name in ((3, 0.15, BLUE, '지금 3 · 0.15'), (100, 0.0875, ORANGE, '후보 100 · 0.0875')):
    ax[0].plot(100 * x, np.where(x <= r, decay(x, k), 0), color=c, lw=2, label=name)
ax[0].set(title='지역 비용과 거리', xlabel='장애물까지 거리 (cm)', ylabel='칸 비용 (0 ~ 254)')
ax[0].legend(frameon=False)
p = [dict(np.load(f)) for f in sorted(glob.glob(os.path.join(work, 'rp_pode1_*_[0-9].npz')))]
rows = np.concatenate([q['rows'] for q in p])
now, cand = (np.concatenate([q['cmd_' + c] for q in p])[:, 0] for c in ('now', 'cand'))
far, inb = d['togo'][rows] > 0.3, d['d_ahead'][rows] < BAND
keep, v = st[rows], d['v'][rows]
names = ['곧은 길\n띠 안', '곧은 길\n띠 밖', 'MPPI 전부\n띠 안', 'MPPI 전부\n띠 밖', '기록 < 0.09\n띠 안',
         '기록 < 0.09\n띠 밖']
sel = [keep & inb, keep & ~inb, far & inb, far & ~inb, far & (v < .09) & inb, far & (v < .09) & ~inb]
for off, y, c, name, mark in ((-.2, v, AQUA, '기록', 'D'), (0, now, BLUE, '계산: 지금 값', 'o'),
                              (.2, cand, ORANGE, '계산: 후보 값', 's')):
    ax[1].plot(np.arange(6) + off, [y[m].mean() for m in sel], mark, color=c, ms=9, label=name)
ax[1].set_xticks(range(6), names, fontsize=8.5)
ax[1].set(title='같은 자리에서 팽창만 바꾼 MPPI 계산 (pode1)', ylabel='명령 vx 평균 (m/s)', ylim=(0.04, 0.125))
ax[1].legend(frameon=False, loc='lower left')
fig.tight_layout()
fig.savefig(os.path.join(out, 'fig2_replay.png'), dpi=130)
