#!/usr/bin/env python3
"""판정 뒤에 더 본 것: 구역별 거리와, 지금 값과 같은 길로 간 goal 요청만의 거리.

사용: extra.py <재생 결과 폴더>
"""
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.spatial import cKDTree

import judge

ZONES = {
    "서쪽 넓은 곳(x < 0.65, y > 0.25)": lambda p: (p[:, 0] < .65) & (p[:, 1] > .25),
    "가운데 통로(폭 0.35)": lambda p: (abs(p[:, 0] - 1.114) < .46) & (abs(p[:, 1] - .579) < .175),
    "남쪽 통로(폭 0.364)": lambda p: (abs(p[:, 0] - 1.114) < .46) & (p[:, 1] < .364),
    "동쪽(x > 1.574)": lambda p: p[:, 0] > 1.574,
}
SAME_M = 0.15       # 두 길이 이보다 안 떨어지면 같은 길로 본다


def measured(d, v):
    """양 끝 0.10 m를 뺀 길 점과 그 점의 치명 칸 거리."""
    lethal, res, origin = judge.load_grid(d["grid"])
    p, at, total = judge.resampled(d["path"][v])
    p = p[(at >= .1) & (at <= total - .1)]
    ij = (p - origin) / res - .5
    return p, map_coordinates(distance_transform_edt(~lethal) * res, [ij[:, 1], ij[:, 0]],
                              order=1, mode="nearest")


def apart(a, b):
    return max(cKDTree(a).query(b)[0].max(), cKDTree(b).query(a)[0].max())


rows = [d for d in judge.load(sys.argv[1])
        if d["first"] and all(d["status"][v] == "ok" for v in judge.NAMES)]
all_ = {v: [measured(d, v) for d in rows] for v in judge.NAMES}
for zone, inside in ZONES.items():
    print(zone, " / ".join(
        f"{judge.NAMES[v]} {100 * np.median(np.concatenate([c[inside(p)] for p, c in got])):.1f}"
        for v, got in all_.items()))
for v in list(judge.NAMES)[1:]:
    pair = [(b, c) for b, c in zip(all_["base"], all_[v]) if apart(b[0], c[0]) <= SAME_M]
    old, new = (np.concatenate([x[i][1] for x in pair]) for i in (0, 1))
    print(f"{judge.NAMES[v]}: 같은 길 {len(pair)}/{len(rows)}, 중앙값 {100 * np.median(old):.1f} -> "
          f"{100 * np.median(new):.1f}, 아래 10 % {100 * np.percentile(old, 10):.1f} -> "
          f"{100 * np.percentile(new, 10):.1f} cm")
