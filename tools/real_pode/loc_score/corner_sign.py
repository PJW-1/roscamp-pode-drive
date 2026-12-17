#!/usr/bin/env python3
"""코너 뒤 방향 오차의 부호가 도는 쪽을 따라가는지 본다(녹화된 AMCL).

    python3 corner_sign.py <자료 폴더> <bag 이름 ...>
"""
import sys
from pathlib import Path

import events as ev
import numpy as np
import score as sc
import truth as tr

print("| bag | 왼쪽 코너 뒤 중앙값 도 | 오른쪽 코너 뒤 중앙값 도 | 도는 쪽으로 앞선 코너 | 앞뒤 치우침 cm | 옆 치우침 cm |\n|---|---|---|---|---|---|")
tot = []
for b in sys.argv[2:]:
    w = Path(sys.argv[1])
    d, T = tr.load(w / "bags" / b, b[-5:]), np.load(w / "truth" / f"{b}.npz")["truth"]
    E = sc.errors(d, T, sc.live(d))
    if b == "fix1_pode2":
        E = E[E[:, 0] < 1797420172]
    C = ev.corners(d, 0, E[-1, 0])
    v = []
    for c, (p, q) in zip(C, ev.after(C)):
        e = E[(E[:, 0] >= p) & (E[:, 0] <= q), 3]
        if len(e):
            v.append((np.sign(c[2]), np.degrees(np.median(e))))
    v = np.array(v)
    tot.append(v)
    M = sc.moving(d, E)
    print(f"| {b} | {np.median(v[v[:, 0] > 0, 1]):+.2f} | {np.median(v[v[:, 0] < 0, 1]):+.2f} |"
          f" {int((v[:, 0] * v[:, 1] > 0).sum())} / {len(v)} | {100 * np.median(M[:, 1]):+.2f} | {100 * np.median(M[:, 2]):+.2f} |")
v = np.concatenate(tot)
print(f"| 모두 | {np.median(v[v[:, 0] > 0, 1]):+.2f} | {np.median(v[v[:, 0] < 0, 1]):+.2f} | {int((v[:, 0] * v[:, 1] > 0).sum())} / {len(v)} | | |")
