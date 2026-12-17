#!/usr/bin/env python3
"""판 기록만(판정 밖): 판 전체와 가장자리 다리 2의 최소 틈 · 자리, 선보다 동쪽으로 나간 거리, AMCL과 참 자세의 차이,
참 자세가 지나간 바닥 비율. 사용(빌드를 source한 셸): detail.py <판 폴더>..."""
import bisect
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[5]
sys.path[:0] = [str(ROOT / "results/2026-12-11/narrow_gap_costmap/scripts/lap")]
import gz_common as gc  # noqa: E402

LINE_X = 1.98 - 0.101  # 틈 0.045의 동쪽 가장자리 선


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def detail(run: Path) -> dict:
    from fleet_core import coverage as cov
    from fleet_core.fleet_map import load_fleet_map
    truth, events, _ = gc.load_bag(run, ["pode3"], "pode3")
    seq = sorted(truth["pode3"])
    ts = [s[0] for s in seq]
    # 판정 도구의 틈은 중심이 벽에서 0.12 m보다 멀면 하한(거리 - 0.0845)이라, 기록은 몸 다각형으로 정확히 센다
    shelves = [[(a, b), (c, b), (c, d), (a, d)] for a, b, c, d in load_fleet_map("v7").sim_shelves]

    def gap(x, y, yaw):
        poly = gc.body_poly(x, y, yaw)
        wall = min(min(p[0], 1.98 - p[0], p[1], 0.98 - p[1]) for p in poly)
        return min([wall, *(gc.poly_gap(poly, r) for r in shelves)])

    gaps = [gap(*s[1:4]) for s in seq]

    def least(t0, t1):
        k = min((i for i, t in enumerate(ts) if t0 <= t <= t1), key=gaps.__getitem__)
        return {"gap_mm": round(1000 * gaps[k], 1), "t": round(ts[k], 2), "x": round(seq[k][1], 4),
                "y": round(seq[k][2], 4), "yaw_deg": round(math.degrees(seq[k][3]))}

    mine = [e for e in events if e[2] == "pode3"]
    at = lambda code, text="": next((t for t, c, _, d in mine if c == code and d.startswith(text)), None)  # noqa: E731
    lap0, lap1 = at("CLEAN_LAP_START"), at("CLEAN_LAP_DONE")
    done2 = at("CLEAN_EDGE_LEG_DONE", "edge 2")
    sent2 = max((t for t, c, _, d in mine if c == "CLEAN_SENT" and d.startswith("edge 2") and t <= (done2 or 0)), default=None)
    out = {"run": run.name, "whole": least(ts[0], ts[-1])}
    amcl = []
    for m in (x[1] for x in gc.read_bag(run / "bag", ["/pode3/amcl_pose"])["/pode3/amcl_pose"]):
        t, p = stamp(m), m.pose.pose
        k = min(max(bisect.bisect_left(ts, t), 1), len(ts) - 1)
        k -= abs(ts[k - 1] - t) < abs(ts[k] - t)
        if abs(ts[k] - t) < 0.1:
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            amcl.append((t, p.position.x - seq[k][1], p.position.y - seq[k][2],
                         math.degrees(math.remainder(yaw - seq[k][3], math.tau))))
    err = [math.hypot(a[1], a[2]) for a in amcl if lap0 <= a[0] <= lap1]
    out["amcl_cm"] = {"max": round(100 * max(err), 1), "median": round(100 * float(np.median(err)), 1)}
    e0, e1 = at("CLEAN_SENT", "edge "), at("CLEAN_EDGE_DONE")
    if e0 and e1:
        out["edge_window"] = least(e0, e1)
    if sent2 is not None:
        # 다리 2를 보낸 때부터 끝난 뒤 8 s(제자리 회전 포함)까지
        t0, t1 = sent2, done2 + 8.0
        near = [(t, dx, dy, dyaw) for t, dx, dy, dyaw in amcl if t0 <= t <= t1]
        worst = max(near, key=lambda a: math.hypot(a[1], a[2]))
        out["leg2"] = {**least(t0, t1), "east_of_line_cm": round(100 * (max(s[1] for s in seq if t0 <= s[0] <= t1) - LINE_X), 1),
                       "east_wall_mm": round(1000 * min(1.98 - max(p[0] for p in gc.body_poly(*s[1:4])) for s in seq if t0 <= s[0] <= t1), 1),
                       "amcl_max_cm": round(100 * math.hypot(worst[1], worst[2]), 1),
                       "amcl_worst_dx_dy_dyaw": [round(worst[1], 3), round(worst[2], 3), round(worst[3], 1)],
                       "done_at": next([round(v, 3) for v in s[1:4]] for s in seq if s[0] >= done2)}
    plan = cov.make_plan(load_fleet_map("v7"))
    path = [tuple(s[1:3]) for s in seq if lap0 <= s[0] <= lap1]
    hit = cov.covered_by(plan.grid, cov.Params(turn_radius_m=0.0), [path[::3]])
    out["truth_floor_cover"] = round(float((hit & plan.grid.floor).sum() / plan.grid.floor.sum()), 4)
    return out


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        print(json.dumps(detail(Path(arg)), ensure_ascii=False))
