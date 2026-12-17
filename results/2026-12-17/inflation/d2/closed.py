#!/usr/bin/env python3
"""닫힌 고리 계산: 길이 새로 나온 때마다 그 자세에서 3 s를 MPPI 계산기로 몰아 평균 vx를 본다(판정 밖, 보기용).

쓰기: closed.py <pkl> <출력 csv> [seed]
그때의 scan 물체는 멈춰 있다고 보고, 제 몸 점은 0.2 s 늦게 따라온다. 로봇은 명령대로 간다(늦음 0.065 s 1차).
"""
import csv
import math
import os
import sys

import numpy as np

from legs import Bag, apply, inverse, wrap
from mppi import Costmap, Mppi

CASES = {'now': (3, 0.15, True), 'cand': (100, 0.0875, True),
         'now_noself': (3, 0.15, False), 'cand_noself': (100, 0.0875, False)}
pkl, out = sys.argv[1:3]
seed = int(sys.argv[3]) if len(sys.argv) > 3 else 0
bag = Bag(pkl)
name = os.path.basename(pkl)[:-4]
with open(out, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['bag', 'leg', 't', 'togo', 'rec_v'] + [f'{c}_{k}' for c in CASES for k in ('v', 'dmin', 'fail')])
    for n, (a, b, _) in enumerate(bag.legs()):
        for t in bag.plan_t[(bag.plan_t >= a) & (bag.plan_t < b - 3.0)] + 0.05:
            path = bag.path(t)
            start = bag.pose(t)
            s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))))
            if s[-1] < 0.75 or bag.speed(t)[0] < 0.05:
                continue
            q = np.array([np.interp(0.15, s, path[:, c]) for c in (0, 1)]) - start[:2]
            if abs(wrap(math.atan2(q[1], q[0]) - start[2])) > 0.5:
                continue                      # RotationShim이 돌릴 자리
            env = bag.points(t)
            body = np.array([p for p in apply(inverse(start), bag.points(t, True))
                             if -0.095 < p[0] < -0.045 and abs(p[1]) < 0.055]).reshape(-1, 2)
            m = (bag.odom[:, 0] >= t) & (bag.odom[:, 0] < t + 3)
            row = [name, n, round(t, 2), round(float(s[-1]), 2), round(float(bag.odom[m, 4].mean()), 4)]
            for c, (k, radius, own) in CASES.items():
                ctl, pose, sp = Mppi(seed), list(start), list(bag.speed(t))
                log, dmin, fail, cm = [list(pose)] * 5, 9.0, 0, None
                i0, vs = 0, []
                for j in range(60):
                    if j % 4 == 0:            # 5 Hz
                        pts = np.vstack((env, apply(log[-5], body))) if own and len(body) else env
                        cm = Costmap(pts, pose, k, radius)
                    i0 += int(np.argmin(np.hypot(*(path[i0:i0 + 60] - pose[:2]).T)))
                    seg = path[i0:i0 + 400]
                    z = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(seg, axis=0).T))))
                    seg = seg[(z <= 1.0) & (np.abs(seg - pose[:2]) < 0.98).all(axis=1)]
                    got = ctl.step(pose, sp, seg, path[-1], cm)
                    if got is None:
                        fail += 1
                        got = (0.0, 0.0)
                    e = 1 - math.exp(-0.05 / 0.065)
                    sp = [sp[0] + e * (got[0] - sp[0]), sp[1] + e * (got[1] - sp[1])]
                    pose = [pose[0] + 0.05 * sp[0] * math.cos(pose[2]),
                            pose[1] + 0.05 * sp[0] * math.sin(pose[2]), pose[2] + 0.05 * sp[1]]
                    log.append(list(pose))
                    vs.append(sp[0])
                    dmin = min(dmin, np.hypot(*(env - pose[:2]).T).min())
                row += [round(float(np.mean(vs)), 4), round(float(dmin), 4), fail]
            w.writerow(row)
            f.flush()
