#!/usr/bin/env python3
"""스캔 stamp와 odom TF 시각이 맞는지(기록만): 1 s 떨어진 두 스캔을 odom 좌표로 옮겨 겹침을 재고, 스캔 시각을 delta만큼
밀었을 때 가장 잘 겹치는 delta를 찾는다. 로봇이 움직이던(|v| > 0.05 또는 |w| > 0.3) 스캔 쌍만 쓴다.

사용법: python3 align_check.py <bag 폴더> <pode>_<run> [...]
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_closing import chain, compose, read_robot  # noqa: E402

DELTAS = [-0.4, -0.3, -0.25, -0.2, -0.15, -0.1, -0.05, 0.0, 0.05, 0.1]


def pts(scan, pose, lid):
    lp = compose(pose, lid)
    r = scan[7].astype(np.float64)
    a = lp[2] + scan[3] + np.arange(r.size) * scan[4]
    ok = np.isfinite(r) & (r >= max(scan[5], 0.15)) & (r <= 1.0)
    return np.c_[lp[0] + r[ok] * np.cos(a[ok]), lp[1] + r[ok] * np.sin(a[ok])]


def main():
    bags = Path(sys.argv[1])
    for name in sys.argv[2:]:
        pode = name.split("_")[0]
        rb = read_robot(bags / name, pode)
        lid = chain(rb["static"], rb["scans"][0][2])
        od = rb["odom"]
        ot = np.array([o[0] for o in od])
        sc = rb["scans"]
        st = np.array([s[1] for s in sc])
        res = {d: {"move": [], "turn": []} for d in DELTAS}
        for k in range(0, len(sc), 5):
            j = np.searchsorted(st, st[k] - 1.0)
            if j >= k or abs(st[k] - 1.0 - st[j]) > 0.06:
                continue
            i = min(np.searchsorted(ot, sc[k][0]), len(od) - 1)
            v, w = od[i][1], od[i][2]
            kind = "turn" if abs(w) > 0.3 else ("move" if abs(v) > 0.05 else None)
            if kind is None:
                continue
            for d in DELTAS:
                p1 = rb["odom_tf"].at(st[k] + d)
                p0 = rb["odom_tf"].at(st[j] + d)
                if p1 is None or p0 is None:
                    continue
                a, b = pts(sc[k], p1, lid), pts(sc[j], p0, lid)
                if len(a) < 30 or len(b) < 30:
                    continue
                dist, _ = cKDTree(b).query(a)
                res[d][kind].append(np.median(dist))
        print(name, "scan recv - stamp median %.3f" % np.median([s[0] - s[1] for s in sc]))
        for kind in ("move", "turn"):
            row = " ".join("%+.2f:%.4f" % (d, np.median(res[d][kind])) for d in DELTAS if res[d][kind])
            print(f"  {kind} (n={len(res[0.0][kind])}) median NN m by delta: {row}")


if __name__ == "__main__":
    main()
