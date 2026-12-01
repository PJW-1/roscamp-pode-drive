"""가장자리 다리 edge 3의 제자리 돌기(|v| < 0.01, |w| > 0.01) 구간: 언제, 어디서, 얼마나.
python3 spin_check.py <판 폴더>...  (analyze.py spin_time과 같은 셈을 구간으로 나눈다)"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cleaner_fix_gz"))
import analyze as A  # noqa: E402

for run in map(Path, sys.argv[1:]):
    bag = A.read_bag(run / "bag", ["/central/events", "/pode3/cmd_vel", "/pode3/sim/truth", "/pode3/FollowWall/state"])
    clean = [(t, m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    legs = []
    for i, (t, m) in enumerate(clean):
        if m.code == "CLEAN_SENT" and m.detail.startswith("edge 3"):
            end = next((t2 for t2, m2 in clean[i + 1:] if m2.code in A.LEG_ENDS), t + 600)
            legs.append((t, end))
    tr = bag["/pode3/sim/truth"]
    tt = np.array([t for t, _ in tr])
    fw = bag["/pode3/FollowWall/state"]
    ft = np.array([t for t, _ in fw])
    for a, b in legs:
        cv = A.within(bag["/pode3/cmd_vel"], a, b)
        last = [min(b, cv[-1][0] + 0.5)] if cv else []
        spans, cur = [], None
        for (t, m), t2 in zip(cv, [t for t, _ in cv[1:]] + last):
            tw = getattr(m, "twist", m)
            spin = abs(tw.linear.x) < 0.01 and abs(tw.angular.z) > 0.01
            if spin:
                if cur is None:
                    cur = [t, t2, tw.angular.z]
                else:
                    cur[1] = t2
            elif cur is not None:
                spans.append(cur)
                cur = None
        if cur is not None:
            spans.append(cur)
        print(f"== {run.name} edge 3 leg {b - a:.1f}s, spin total {sum(s[1] - s[0] for s in spans):.2f}s")
        for s0, s1, w in spans:
            k = int(np.searchsorted(tt, s0)) - 1
            p = tr[k][1].pose.pose
            j = int(np.searchsorted(ft, s0)) - 1 if len(ft) else -1
            f = fw[j][1] if j >= 0 else None
            print(f"  t+{s0 - a:5.2f}..{s1 - a:5.2f} ({s1 - s0:.2f}s) w {w:+.2f} at ({p.position.x:.3f},{p.position.y:.3f},"
                  f"{math.degrees(A.yaw_of(p.orientation)):6.1f})"
                  + ("" if f is None else f" fw seen {f.wall_seen} side {f.side} shift {f.applied_shift:+.4f}"))
