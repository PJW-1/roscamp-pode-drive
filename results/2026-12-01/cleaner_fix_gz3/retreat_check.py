"""11.5 판(cleaner_fix_1201b)의 edge 2 뒤 물러나기(clean_edge_back) 동안 참 자세·AMCL·경로 거리.
python3 retreat_check.py <판 폴더>..."""
import json
import math
import sys
from pathlib import Path

import numpy as np

W = Path("/mnt/c/Users/pjw/ros2camp/pd-cleaner-fix2/results/2026-12-01")
sys.path.insert(0, str(W / "cleaner_fix_gz"))
import analyze as A  # noqa: E402
from fleet_core import coverage as C  # noqa: E402


def signed_dev(poly, p):
    """꺾은선에서 p까지 거리와 왼쪽(+)/오른쪽(-) 부호(진행 방향 기준)."""
    best = None
    for a, b in zip(poly, poly[1:]):
        L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
        if L2 < 1e-12:
            continue
        t = max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L2))
        q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        d = math.dist(p, q)
        if best is None or d < best[0]:
            cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
            best = (d, math.copysign(d, cross), q)
    return best


for run in map(Path, sys.argv[1:]):
    rec = [json.loads(x) for x in open(run / "fleet_record.jsonl") if x.strip().startswith("{")]
    rts = [r for r in rec if r.get("out") == "RetreatCmd" and r.get("robot") == "pode3"
           and r["path"] and abs(r["path"][0][0] - 1.89) < 0.03 and r["path"][0][1] > 0.2]
    if not rts:
        print(run.name, "no edge retreat")
        continue
    path = [(p[0], p[1]) for p in rts[0]["path"]]
    rpath = C.rounded(path, 0.10)
    bag = A.read_bag(run / "bag", ["/central/events", "/pode3/sim/truth", "/pode3/amcl_pose", "/pode3/cmd_vel"])
    ev = [(t, m) for t, m in bag["/central/events"] if m.code.startswith("CLEAN")]
    t0 = next(t for t, m in ev if m.code == "CLEAN_SENT" and "clean_edge_back" in m.detail)
    t1 = next((t for t, m in ev if t > t0 and m.code in A.LEG_ENDS), t0 + 60)
    tr = [(t, m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))
          for t, m in bag["/pode3/sim/truth"] if t0 <= t <= t1]
    am = [(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in bag["/pode3/amcl_pose"]]
    at = np.array([a[0] for a in am])
    cv = [(t, m) for t, m in bag["/pode3/cmd_vel"] if t0 <= t <= t1]
    ct = np.array([t for t, _ in cv])
    print(f"== {run.name} retreat path {[(round(x, 3), round(y, 3)) for x, y in path]} leg {t1 - t0:.1f}s")
    worst = min(tr, key=lambda r: A.wall_gap(r[1], r[2], r[3])[0])
    for t, x, y, yaw in tr[::10] + [worst]:
        gap, wall = A.wall_gap(x, y, yaw)
        d_truth = signed_dev(rpath, (x, y))
        j = int(np.searchsorted(at, t)) - 1
        ax, ay = (am[j][1], am[j][2]) if j >= 0 else (math.nan, math.nan)
        d_amcl = signed_dev(rpath, (ax, ay))
        k = int(np.searchsorted(ct, t)) - 1
        v = w = math.nan
        if k >= 0:
            tw = getattr(cv[k][1], "twist", cv[k][1])
            v, w = tw.linear.x, tw.angular.z
        tag = " <worst" if (t, x, y, yaw) == worst else ""
        print(f"t {t - t0:5.1f} truth ({x:.3f},{y:.3f},{math.degrees(yaw):6.1f}) gap {gap * 1000:6.1f}{wall} "
              f"dev_truth {d_truth[1] * 1000:6.1f} amcl-truth ({(ax - x) * 1000:5.1f},{(ay - y) * 1000:5.1f}) "
              f"dev_amcl {d_amcl[1] * 1000:6.1f} v {v:.3f} w {w:.3f}{tag}")
