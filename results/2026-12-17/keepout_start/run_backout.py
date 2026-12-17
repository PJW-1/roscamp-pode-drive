#!/usr/bin/env python3
"""W로 들어가다 금지 구역 띠 안에서 막히는 장면을 헤드리스로 끔 · 켬 5판씩 돌린다.

    PYTHONPATH=pc/fleet_core:sim/fake_robots python3 run_backout.py <결과.csv>
    PYTHONPATH=<main의 같은 두 폴더> python3 run_backout.py <결과.csv> main   # 스위치가 없는 main 코드로 끔 5판만

물체가 작업대 안(1.79, 0.59)에 150초까지 놓여 있고, 처음 온 로봇이 Q1 -> W_F 길의 y 0.33 ~ 0.395에서 막힌다.
가짜 Nav2는 진짜처럼 금지 구역 안에서 출발하는 goal의 길을 못 만든다(keepout_start). 주문 3건.
판마다 사건 전부를 <결과 폴더>/events_<끔|켬>_<seed>.txt에 남긴다.
"""
import csv
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from fake_robots.world import Obstacle, ZoneWorld
from fake_robots.world.runs import RETREAT
from fake_robots.world.stations import six_orders

BOX = Obstacle(1.79, 0.59, 0.05, 0.0, 150.0)
SEEDS, LIMIT_S = range(1, 6), 900.0


def in_strip(site, r):
    """관제 구역은 홀인데 Nav2 금지 구역(WORK_DOCK + 0.06 m) 안인 띠."""
    return site.zone_at(r.x, r.y) == "HALL" and 1.72 <= r.x < 1.98 and 0.33 <= r.y < 0.69


def backing(robot):
    """지금 뒤로 물러나는 중인지(order 안의 조각 포함)."""
    run = robot.run
    run = getattr(run, "sub", None) or run
    return run is not None and run.kind == RETREAT


def job(args):
    on, seed, out = args
    ours = {} if on is None else dict(overrides={"keepout_backout": on}, keepout_start=True)
    w = ZoneWorld("v7", seed=seed, orders=six_orders(count=3), injections=[BOX], **ours)
    row = dict(switch={None: "main", True: "켬", False: "끔"}[on], seed=seed, strip_s=0.0, backs=0, back_gap_m="", nav_from_keepout=0)
    gap, was, seen = math.inf, set(), 0
    while not w.orders_done() and w.t < LIMIT_S:
        w.step()
        boxes = w.schedule.objects_now(w.t)
        now = set()
        for name, r in w.robots.items():
            if in_strip(w.site, r) and r.run and r.run.blocked:
                row["strip_s"] += w.dt
            if backing(r):
                now.add(name)
                gap = min([gap, *(math.dist(r.pose, b[:2]) - w.radius - b[2] for b in boxes),
                           *(math.dist(r.pose, o.pose) - 2 * w.radius for o in w.robots.values() if o is not r)])
        row["backs"] += len(now - was)
        was = now
        for _, name, res in w.results[seen:]:
            r = w.robots[name]
            row["nav_from_keepout"] += res.reason == "NAV_ABORTED" and in_strip(w.site, r)
        seen = len(w.results)
    codes = w.event_codes()
    row |= dict(strip_s=round(row["strip_s"], 1), back_gap_m="" if gap == math.inf else round(gap, 3),
                contact=int(gap < 0), guard_stops=w.guard_stops, violations=len(w.violations),
                isolated=codes.count("ROBOT_ISOLATED"),
                orders=f"{sum(r.status == 'SHIPPED' for r in w.central.reports)}/3", done=int(w.orders_done()), t_s=round(w.t, 1))
    Path(out, f"events_{row['switch']}_{seed}.txt").write_text(
        "".join(f"{t:7.1f} {e.robot:7} {e.level:5} {e.code}: {e.detail}\n" for t, e in w.events))
    return row


if __name__ == "__main__":
    folder = Path(sys.argv[1]).parent
    cells = (None,) if sys.argv[2:] == ["main"] else (False, True)
    with ProcessPoolExecutor(5) as pool:
        rows = list(pool.map(job, [(on, seed, folder) for on in cells for seed in SEEDS]))
    with open(sys.argv[1], "w", newline="") as f:
        table = csv.DictWriter(f, rows[0])
        table.writeheader()
        table.writerows(rows)
    for r in rows:
        print(r)
