#!/usr/bin/env python3
"""실물 판 기록 되짚기: 청소 줄을 달리던 순간마다 그때 쥔 비용 지도로 앞 막힘 검사를 다시 해 본다.

    python3 replay_watch.py <fleet_TAG.jsonl> ...     # 관제 환경(fleet_core)에서

검사 방식마다 막힘으로 본 줄 다리 수와, 처음 본 칸의 자리 · 그 칸에서 가장 가까운 아는 것(진열대 · 벽 · 금지 구역)까지의 거리를 낸다.
"""
import json
import math
import sys
import time
from pathlib import Path

from fleet_core.common.params import load_params
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.keepout import keepout_rects
from fleet_core.traffic.zone.clean_avoid import LethalMap, project, walk
from fleet_core.traffic.zone.cleaning import CleanPlan

PADS = (0.0, 0.03, 0.05, 0.06, 0.07, 0.08)
NEW = "고친 규칙"  # 빈칸 위이거나 아는 것에서 clean_avoid_known_m 밖


def gap(rect, c):
    return math.hypot(max(rect[0] - c[0], 0.0, c[0] - rect[2]), max(rect[1] - c[1], 0.0, c[1] - rect[3]))


def main():
    p, site = load_params(), load_fleet_map("v7")
    plan = CleanPlan(site)
    x0, y0, x1, y1 = plan.grid.box
    rects = [*plan.solids, *keepout_rects(site)]

    def known(c):
        return min(c[0] - x0, x1 - c[0], c[1] - y0, y1 - c[1], *(gap(r, c) for r in rects))

    def floor(c):
        cell = plan.grid.cell(c)
        return cell is not None and bool(plan.free[cell[1], cell[0]])

    for path in sys.argv[1:]:
        lmap, leg, pos, legs, hits = None, None, {}, 0, {}
        where = {k: [] for k in ("빈칸만", NEW, *PADS)}
        for text in open(path):
            try:
                r = json.loads(text)
            except ValueError:
                continue
            kind, a = r.get("in"), r.get("args")
            if kind == "on_costmap":
                lmap = (a[0], LethalMap.from_runs(*a[1:7], r["t"]))
            elif r.get("out") == "MoveCmd" and str(r.get("target_id", "")).startswith("clean_"):
                leg = None
                if r["target_id"].startswith("clean_line_"):
                    leg, hits, legs = (r["robot"], r["goal_id"], [q[:2] for q in r["path"]]), set(), legs + 1
            elif r.get("out") == "CancelCmd" and leg and r.get("robot") == leg[0]:
                leg = None
            elif kind == "on_move_result" and leg and a[0] == leg[0] and a[1] == leg[1]:
                leg = None
            elif kind == "on_robot_state":
                pos[a[0]] = a[1:3]
                if not leg or a[0] != leg[0] or not lmap or lmap[0] != a[0] or r["t"] - lmap[1].at > p.clean_avoid_map_age_s:
                    continue
                m, pts = lmap[1], leg[2]
                here = project(pts, a[1:3])
                end = min(here + p.clean_avoid_look_m, sum(math.dist(u, v) for u, v in zip(pts, pts[1:])))
                others = [q for n, q in pos.items() if n != a[0]]
                cells = {c for _, q in walk(pts, here, end, plan.grid.res) for c in m.near(q, p.footprint_radius_m)
                         if all(math.dist(c, o) > p.near_m for o in others)}
                for key, out in where.items():
                    if key in hits:
                        continue
                    found = [c for c in cells if (floor(c) if key == "빈칸만" else floor(c) or known(c) > p.clean_avoid_known_m
                                              if key == NEW else known(c) > key)]
                    if found:
                        c = min(found, key=lambda c: math.dist(c, a[1:3]))
                        hits.add(key)
                        out.append(f"{time.strftime('%T', time.localtime(r['t']))} ({c[0]:.2f}, {c[1]:.2f}) {known(c)*100:.1f} cm {len(found)}칸")
        print(f"== {Path(path).name}: 줄 다리 {legs}")
        for key, out in where.items():
            print(f"  {key if isinstance(key, str) else f'아는 것에서 {key*100:.0f} cm 밖'}: {len(out)}", "; ".join(out[:14]))


main()
