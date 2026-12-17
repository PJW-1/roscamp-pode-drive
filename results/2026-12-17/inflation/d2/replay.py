#!/usr/bin/env python3
"""기록된 자세 · 속도 · 길 · scan을 MPPI 계산기에 넣어 팽창 값마다 명령을 낸다.

쓰기: replay.py <pkl> <samples.npz> <출력 npz> [seed]
MPPI가 낸 명령(vx가 정확히 0이 아닌 것)만 되풀이한다. 정확히 0이면 RotationShim · settle · 멈춤이다.
"""
import os
import sys

import numpy as np

from legs import Bag
from mppi import Costmap, Mppi, cost_critic

# 이름: (cost_scaling, 반지름, CostCritic weight, 제 몸 점을 넣나)
CASES = {'now': (3, 0.15, 1, True), 'cand': (100, 0.0875, 1, True),
         'now_noself': (3, 0.15, 1, False), 'cand_noself': (100, 0.0875, 1, False),
         'now_w0.5': (3, 0.15, 0.5, True), 'k15': (15, 0.15, 1, True), 'k40': (40, 0.10, 1, True)}

pkl, table, out = sys.argv[1:4]
seed = int(sys.argv[4]) if len(sys.argv) > 4 else 0
bag = Bag(pkl)
name = os.path.basename(pkl)[:-4]
d = dict(np.load(table))
rows = np.flatnonzero((d['bag'] == name) & (d['v'] != 0) & (d['togo'] > 0.15))
res = {c: np.full((len(rows), 2), np.nan) for c in CASES}
# 앞 길을 로봇이 0.12 / 0.06 m/s로 갈 때의 CostCritic 점수와 앞 길 0.34 m의 평균 비용
probe = {c: np.full((len(rows), 3), np.nan) for c in CASES}
ctl = {c: Mppi(seed) for c in CASES}
last = None
for n, r in enumerate(rows):
    t = d['t'][r]
    if last is None or t - last > 0.3:
        for m in ctl.values():
            m.reset()
    last = t
    pose, speed = bag.pose(t + 0.055), bag.speed(t + 0.055)
    path = bag.path(t)
    goal = path[-1]
    s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))))
    path = path[(s <= 1.0) & (np.abs(path - pose[:2]) < 0.98).all(axis=1)]
    if len(path) < 25:
        continue
    s = s[:len(path)]
    up = np.floor(t / 0.2) * 0.2            # 지역 costmap은 5 Hz
    at = bag.pose(up)
    for c, (k, radius, weight, own) in CASES.items():
        cm = Costmap(bag.points(up, own), at, k, radius)
        got = ctl[c].step(pose, speed, path, goal, cm, weight)
        res[c][n] = (-9, 0) if got is None else got
        for j, v in enumerate((0.12, 0.06)):
            q = np.arange(56) * 0.05 * v
            x, y = np.interp(q, s, path[:, 0]), np.interp(q, s, path[:, 1])
            h = np.arctan2(np.interp(q + 0.03, s, path[:, 1]) - y, np.interp(q + 0.03, s, path[:, 0]) - x)
            sc, coll = cost_critic(cm, x[None], y[None], h[None], d['togo'][r] < 0.3, weight)
            probe[c][n, j] = np.nan if coll[0] else sc[0]
        probe[c][n, 2] = cm.at(path[s <= 0.34, 0], path[s <= 0.34, 1]).mean()
np.savez(out, rows=rows, **{f'cmd_{c}': a for c, a in res.items()},
         **{f'probe_{c}': a for c, a in probe.items()})
for c, a in res.items():
    ok = np.isfinite(a[:, 0]) & (a[:, 0] > -9)
    print(name, c, 'n', ok.sum(), '실패', int((a[:, 0] == -9).sum()),
          '기록 %.3f 계산 %.3f' % (d['v'][rows][ok].mean(), a[ok, 0].mean()),
          'r %.2f' % np.corrcoef(d['v'][rows][ok], a[ok, 0])[0, 1])
