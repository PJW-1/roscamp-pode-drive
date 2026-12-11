"""판정기 함수(analyze_gz.truth · body · poly_gap · gaps)로 벽 · 진열대 틈을 다시 잰다. 읽기만 한다."""
import json, math, sys
from pathlib import Path
SRC = Path.home() / "gg_build/s1211/g4/src"
sys.path.insert(0, str(SRC / "results/2026-12-02/cleaner_v7_stuck/gz"))
import analyze_gz as gz

def inside(p, r):
    return r[0] < p[0] < r[2] and r[1] < p[1] < r[3]

def depth(poly, r):
    """몸 꼭짓점이 사각형 안으로 들어간 최대 깊이(m), 없으면 0."""
    d = 0.0
    for px, py in poly:
        if inside((px, py), r):
            d = max(d, min(px - r[0], r[2] - px, py - r[1], r[3] - py))
    return d

def rect_in_body(poly, r):
    """사각형 꼭짓점이 몸 다각형 안에 있는지(볼록 다각형, 부호 검사)."""
    out = []
    n = len(poly)
    for c in gz.rect(r):
        s = [ (poly[(i+1)%n][0]-poly[i][0])*(c[1]-poly[i][1]) - (poly[(i+1)%n][1]-poly[i][1])*(c[0]-poly[i][0]) for i in range(n)]
        if all(v > 0 for v in s) or all(v < 0 for v in s):
            out.append(c)
    return out

root = Path.home() / "gz_runs/s1212h4/h4"
print("FOOTPRINT", gz.FOOTPRINT)
print("bounds", gz.SITE.bounds())
for i, r in enumerate(gz.SITE.shelves):
    print("shelf", i, r)
for run in sys.argv[1:]:
    tr = gz.truth(root / run / "bag")
    print("==", run, {k: len(v) for k, v in tr.items()})
    print("judge gaps (::2 on pode1 clock):", json.dumps(gz.gaps(tr)))
    # 모든 표본, 로봇마다 따로
    x0, y0, x1, y1 = gz.SITE.bounds()
    for n in gz.ROBOTS:
        best = (math.inf, None)
        bad = []
        wbest = (math.inf, None)
        for t, x, y, yaw in tr[n]:
            pa = gz.body(x, y, yaw)
            w = min(min(px - x0, x1 - px, py - y0, y1 - py) for px, py in pa)
            if w < wbest[0]:
                wbest = (w, (round(t, 2), round(x, 4), round(y, 4), round(math.degrees(yaw), 1)))
            for i, r in enumerate(gz.SITE.shelves):
                if r[0] - 0.15 <= x <= r[2] + 0.15 and r[1] - 0.15 <= y <= r[3] + 0.15:
                    g = gz.poly_gap(pa, gz.rect(r))
                    if g < best[0]:
                        best = (g, (round(t, 2), round(x, 4), round(y, 4), round(math.degrees(yaw), 1), i))
                    if g <= 0.0:
                        bad.append((round(t, 2), round(x, 4), round(y, 4), round(math.degrees(yaw), 1), i,
                                    round(depth(pa, r), 4), len(rect_in_body(pa, r))))
        print(n, "wall min", round(wbest[0], 4), wbest[1], "| shelf min", round(best[0], 4), best[1], "| samples<=0:", len(bad))
        if bad:
            print("  first", bad[0], "last", bad[-1], "max depth", max(b[5] for b in bad))
            for b in bad[:: max(1, len(bad)//12)]:
                print("  ", b)
