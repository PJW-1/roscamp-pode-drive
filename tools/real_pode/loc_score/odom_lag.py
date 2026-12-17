#!/usr/bin/env python3
"""바퀴 odom과 EKF odom의 방향이 라이다 정답보다 얼마나 늦은지 코너에서 잰다.

    python3 odom_lag.py <자료 폴더> <ekf 폴더> <bag 이름 ...>
"""
import math
import sys
from pathlib import Path

import events as ev
import numpy as np
import sweep
import truth as tr


def lag(tt, ty, odom, C):
    """(늦은 시간 s, 그대로 어긋난 rms 도, 시각을 맞추면 남는 rms 도). 코너마다 일정한 차이는 뺀다."""
    y, out = np.unwrap(odom[:, 3]), []
    for s in np.arange(-0.15, 0.2, 0.005):
        e = []
        for a, b, _ in C:
            m = (tt > a - ev.BEFORE) & (tt < b + ev.AFTER)
            q = np.interp(tt[m] + s, odom[:, 0], y) - ty[m]
            e.append(q - np.median(q))
        out.append((math.degrees(np.sqrt(np.mean(np.concatenate(e) ** 2))), s))
    best = min(out)
    return best[1], min(out, key=lambda x: abs(x[1]))[0], best[0]


if __name__ == "__main__":
    data, ekf = Path(sys.argv[1]), Path(sys.argv[2])
    print("| bag | 무엇 | 정답보다 늦은 시간 ms | 도는 동안 어긋남 rms 도 | 시각을 맞추면 도 |\n|---|---|---|---|---|")
    for b in sys.argv[3:]:
        d, T = tr.load(data / "bags" / b, b[-5:]), np.load(data / "truth" / f"{b}.npz")["truth"]
        E = np.load(ekf / f"{b}.npz")["odom"]
        C = ev.corners(d, max(T[0, 0], E[0, 0]), min(sweep.T1.get(b, math.inf), E[-1, 0]))
        for name, o in (("바퀴", d.odom), ("EKF", E)):
            s, now, left = lag(*ev.truth_yaw(T), o, C)
            print(f"| {b} | {name} | {1e3 * s:+.0f} | {now:.2f} | {left:.2f} |")
