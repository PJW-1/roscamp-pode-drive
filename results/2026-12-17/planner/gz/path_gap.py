#!/usr/bin/env python3
"""참고: 계획된 길(점)과 진열대 · 벽 · 서 있는 장애물 사이의 최소 거리. path_gap.py <판 묶음 폴더>   판 평균으로 견준다."""
import glob
import gzip
import json
import math
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/nav_bench"))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402


def gap(p, r):
    x0, y0, x1, y1 = r
    return math.hypot(max(x0 - p[0], 0, p[0] - x1), max(y0 - p[1], 0, p[1] - y1))


for scene in ("e3q2_cart_side", "oi_me"):
    cfg = mv.load(Path(__file__).parent / f"scenes/{scene}.yaml")
    rects = [(min(c[0] for c in r), min(c[1] for c in r), max(c[0] for c in r), max(c[1] for c in r)) for r in mt.arena_rects()]
    for name in cfg["scenarios"][scene]:
        m = cfg["movers"][name]
        (x, y), (lx, ly) = m.path[0], m.size[:2]
        rects.append((x - lx / 2, y - ly / 2, x + lx / 2, y + ly / 2))
    out = {}
    for kind in ("smac4", "navfn"):
        legs = []
        for f in sorted(glob.glob(f"{sys.argv[1]}/{scene}_{kind}/legs/*.json*")):
            d = json.load((gzip.open if f.endswith(".gz") else open)(f))
            plans = [pts for t, pts in d["plans"] if d["t_start"] <= t <= d["t_end"] and pts]
            legs.append(st.mean(min(gap(p, r) for p in pts for r in rects) for pts in plans) * 100)
        out[kind] = legs
    a, b = out["smac4"], out["navfn"]
    se2 = 2 * math.sqrt(st.variance(a) / len(a) + st.variance(b) / len(b))
    print(f"{scene}: 길 최소 거리 Smac {st.mean(a):.2f} - NavFn {st.mean(b):.2f} = {st.mean(a) - st.mean(b):+.2f} cm (2SE {se2:.2f})")
