#!/usr/bin/env python3
"""TT-75 G5: 끼임 의심 메시지마다 앞뒤 시각을 늘어놓는다(시뮬 초).

- static_watch 메시지(의심 켬 · 끔)
- 그 다리의 controller 주기 끝(FollowWall/state가 0.5 s 넘게 끊긴 앞 마지막 시각 = Nav2가 goal을 끝낸 때)
- 관제 사건(CLEAN_SENT · CLEAN_*_DONE · CLEAN_NO_PROGRESS 등)
- 그 사이 odom 속도(v, w)의 부호 바뀜 수(제자리 흔들기)

쓰기: python3 timeline.py <extract.npz>...
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np


def main():
    for path in map(Path, sys.argv[1:]):
        z = dict(np.load(path, allow_pickle=True))
        cyc = z["cycles"][:, 0]
        gaps = np.nonzero(np.diff(cyc) > 0.5)[0]
        ends = np.append(cyc[gaps], cyc[-1])
        starts = np.insert(cyc[gaps + 1], 0, cyc[0])
        ev = [(float(e[0]), e[1], e[3]) for e in z["events"] if e[2] == "fleet_manager" or True]
        od = z["odom"]
        print(f"== {path.stem}")
        for r in z["watch"]:
            t = float(r[0])
            if not r[2]:
                continue
            k = int(np.searchsorted(ends, t))
            leg = (float(starts[k]), float(ends[k])) if k < len(ends) else (None, None)
            near = [e for e in ev if t - 15 <= e[0] <= t + 5]
            sel = (od[:, 0] >= t - 3.0) & (od[:, 0] <= t)
            w = od[sel, 5]
            flips = int(np.sum(np.diff(np.sign(w[np.abs(w) > 0.02])) != 0))
            print(f"suspect at {t:.2f}: leg cycles {leg[0]:.2f}..{leg[1]:.2f}"
                  f" (leg end - suspect {leg[1] - t:+.2f} s), odom w sign flips in window {flips},"
                  f" |w| integral {np.sum(np.abs(w)) * np.median(np.diff(od[sel, 0])):.3f} rad,"
                  f" net {np.sum(w) * np.median(np.diff(od[sel, 0])):+.3f} rad")
            for e in near:
                print(f"    event {e[0]:8.2f} {e[1]} {str(e[2])[:90]}")
        print("  static_watch:", [(round(float(r[0]), 2), bool(r[2]), bool(r[3])) for r in z["watch"]])


if __name__ == "__main__":
    main()
