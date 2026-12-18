#!/usr/bin/env python3
# 사용: python3 r3check.py <tools 폴더> <판 폴더>... (README 10절 3차 검토 영향 재기)
"""3차 지적 영향 재기(README 10절): 정의를 채우는 모든 구간의 합집합 덩어리, 덩어리 안 cmd_vel 최대 간격, 참 자세 표본 간격.
덩어리 하나가 머묾 하나는 아니다(합집합의 끝은 덩어리 첫 자세에서 2 cm를 넘을 수 있다). 덩어리마다 머묾이 하나 넘게 들어 있고,
어떤 머묾도 덩어리 하나 안에 든다는 위 · 아래 한계로만 쓴다. 1 s 창은 10 ms 격자로 검사한다: 격자가 거절하면 실제로도 명령이
하나 이하인 창이 있다. 격자 사이를 놓쳐 너그러워질 수 있으므로, 덩어리 안 cmd_vel 최대 간격이 0.5 s보다 짧은지 따로 본다."""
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
if __name__ == "__main__":
  for f in sys.argv[2:]:
      truth, cmds = stay.load(Path(f))
      gaps = [b[0] - a[0] for r in stay.CARRIERS for a, b in zip(truth[r], truth[r][1:])]
      u = {r: union_stays(truth[r], cmds[r]) for r in stay.CARRIERS}
      got = [(r, round(a, 1), round(b - a, 1)) for r in u for a, b in u[r]]
      print(Path(f).name, "union", len(got), round(sum(g[2] for g in got), 1), got, "| truth gap median %.3f max %.3f s" % (st.median(gaps), max(gaps)))
      for r in u:
          for a, b in u[r]:
              c = cmds[r][bisect_left(cmds[r], a):bisect_right(cmds[r], b)]
              print(f"  {r} {a:.1f} block {b - a:.1f} s: cmd_vel max gap {max(y - x for x, y in zip(c, c[1:])):.3f} s")
