#!/usr/bin/env python3
# 사용: python3 r3check.py <tools 폴더> <판 폴더>... (README 10절 3차 검토 영향 재기)
"""3차 지적 영향 재기: 정의를 채우는 모든 구간의 합집합(10 ms 격자로 1 s 창 검사), 참 자세 표본 간격."""
import math, sys, statistics as st
from bisect import bisect_left, bisect_right
sys.path.insert(0, sys.argv[1]); import stay
from pathlib import Path
def ok_cmd(cmds, t0, t1):
    t = t0 + 1.0
    while t <= t1 + 1e-9:
        if bisect_right(cmds, t) - bisect_right(cmds, t - 1.0) <= 1: return False
        t += 0.01
    return True
def union_stays(tr, cmds):
    ivs = []
    for i, (t0, x0, y0, a0) in enumerate(tr):
        if math.hypot(x0 - stay.SPOT[0], y0 - stay.SPOT[1]) > stay.NEAR: continue
        j = i
        while j + 1 < len(tr):
            t, x, y, a = tr[j + 1]
            if math.hypot(x - x0, y - y0) > stay.MOVE_M or stay.adiff(a, a0) > stay.TURN_RAD: break
            j += 1
        # 자세로 늘린 끝에서 명령 조건이 맞는 가장 긴 끝을 찾는다
        while j > i and tr[j][0] - t0 > stay.MIN_S and not ok_cmd(cmds, t0, tr[j][0]): j -= 1
        if tr[j][0] - t0 > stay.MIN_S and ok_cmd(cmds, t0, tr[j][0]): ivs.append((t0, tr[j][0]))
    ivs.sort(); out = []
    for a, b in ivs:
        if out and a <= out[-1][1]: out[-1][1] = max(out[-1][1], b)
        else: out.append([a, b])
    return out
for f in sys.argv[2:]:
    truth, cmds = stay.load(Path(f))
    gaps = [b[0] - a[0] for r in stay.CARRIERS for a, b in zip(truth[r], truth[r][1:])]
    u = {r: union_stays(truth[r], cmds[r]) for r in stay.CARRIERS}
    got = [(r, round(a, 1), round(b - a, 1)) for r in u for a, b in u[r]]
    print(Path(f).name, "union", len(got), round(sum(g[2] for g in got), 1), got, "| truth gap median %.3f max %.3f s" % (st.median(gaps), max(gaps)))
