#!/usr/bin/env python3
"""D15 소리 없는 멈춤: 쥘 수 없는 지점 곁에 선 청소 로봇이 사건 없이 서 있는지 센다(v7 헤드리스)."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get("CODE", HERE.parents[3]))
sys.path[:0] = [str(REPO / p) for p in ("tools", "pc/fleet_core", "sim/fake_robots", "results/2026-12-16/clean_nav2_avoid")]

ROBOTS = {"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"}
CLEANER = "pode3"
DEMO = {"clean_avoid": True, "clean_route_legs": True, "clean_skip_parked": True, "clean_nav2_avoid": True,
        "clean_trim_parked": True, "clean_avoid_remember": True, "clean_max_laps": 2}
CELLS = {"off": {}, "na": {"clean_private_leave": True}, "da": {"clean_private_goal_m": 0.25}}
# 바퀴마다 이 줄들의 시작점에서 한 번씩 goal이 실패한다. 선 자리는 쥘 수 없는 지점 쪽으로 어긋난다.
# 어긋남은 스위치를 끈 줄 시작점에서 그 지점까지 REST_M만 남는 크기다(12-12 Gazebo 2 · 3판의 멈춘 자리)
STOP_LINES = (4, 7, 10)
REST_M = (0.167, 0.176)
BESIDE_M = 0.18
SILENT_S = 10.0  # 쥘 수 없는 지점 BESIDE_M 안에서 청소 로봇 사건 없이 이만큼 넘게 서 있으면 한 번
STILL_M = 0.02


def stop_world(base, rng, shifts):
    """줄 시작점에 닿으면 어긋난 자리에 서서 goal이 실패하는 세계."""
    from fake_robots.world.runs import FollowRun

    class Stops(FollowRun):
        def step(self, ctx, robot):
            result = super().step(ctx, robot)
            return self.done(False, "NAV_ABORTED") if result is not None else None

    class StopWorld(base):
        used = frozenset()

        def _move_run(self, r, cmd):
            job = self.traffic._cleaners.get(r.name)
            leg = job.leg if job is not None else None
            key = (job.lap, leg.line) if leg is not None else None
            if (leg is None or cmd.mode == "nav_goal" or leg.kind != "line" or leg.line not in STOP_LINES
                    or key in self.used):
                return super()._move_run(r, cmd)
            self.used = self.used | {key}
            start = job.segs[leg.line][0]
            node = min(self.private, key=lambda q: math.dist(q, start))
            push = math.dist(node, self.plain[leg.line][0]) - rng.uniform(*REST_M)
            d = math.dist(node, start)
            end = tuple(start[i] + (node[i] - start[i]) * push / d for i in (0, 1))
            shifts.append([round(self.t, 1), leg.line, round(d, 3), round(d - push, 3)])
            return Stops(cmd.goal_id, [(r.x, r.y), *[p[:2] for p in cmd.path[1:-1]], end], end, None,
                         self.top_speed_mps * r.profile.speed_factor, 1.0, turn_at_end=False)

    return StopWorld


def run(task):
    cell, seed, orders, at, over, shift, limit = task
    import run_scenes
    from fake_robots.world.stations import six_orders
    from fleet_core.fleet_map import SHARED
    from fake_robots.world.robot import Imperfections
    from fleet_core import coverage
    over = {**DEMO, **over, **CELLS[cell]}
    # 서 있는 로봇의 AMCL 자세는 흔들리지 않으므로 보고 잡음을 뺀다
    shifts, rng = [], random.Random(seed)
    cls = run_scenes.world_class(at, [])
    w = (stop_world(cls, rng, shifts) if shift else cls)(layout="v7", seed=seed, robots=dict(ROBOTS), overrides=over, cleaners=(CLEANER,),
                                       rng_per_robot=True, imperfect=Imperfections(pose_noise_m=0.0), orders=six_orders(count=orders))
    site, t = w.site, w.traffic
    private = [site.node_pose(n) for n, node in site.nodes.items() if n not in getattr(site, "front_only", ())
               and (node.zone is None or site.zones[node.zone].kind != SHARED)]
    w.private, w.plain = private, [(a, b) for a, b, _ in coverage.make_plan(site, coverage.Params()).lines]
    job, body = t._cleaners[CLEANER], w.robots[CLEANER]
    seen, silent, gap = 0, [], math.inf

    def beside(p):
        return min(math.dist(q, p) for q in private) <= BESIDE_M

    spot = last = (body.x, body.y)
    since, done_at, laps_at = 0.0, None, None
    while w.t < limit and not (done_at and laps_at):
        w.step()
        events = [e for _, e in w.events[seen:] if e.robot == CLEANER]
        seen = len(w.events)
        if any(e.code == "CLEAN_LAPS_END" for e in events):
            laps_at = w.t
        done_at = done_at or (w.t if w.orders_done() else None)
        for name, r in w.robots.items():
            if name != CLEANER:
                gap = min(gap, math.dist((r.x, r.y), (body.x, body.y)))
        if events or math.dist(spot, (body.x, body.y)) > STILL_M or laps_at:
            if w.t - since > SILENT_S and beside(last):
                silent.append([round(since, 1), round(w.t - since, 1), round(spot[0], 3), round(spot[1], 3), where])
            spot, since = (body.x, body.y), w.t
        last = (body.x, body.y)  # 멈춘 자리
        where = f"{job.stage} goal={job.goal_id is not None or t._robots[CLEANER].goal is not None}"
    if w.t - since > SILENT_S and beside(last) and not laps_at:
        silent.append([round(since, 1), round(w.t - since, 1), round(spot[0], 3), round(spot[1], 3), where])
    ev = [(round(s, 1), e.robot, e.code, e.detail) for s, e in w.events]
    codes = [c for _, r, c, _ in ev if r == CLEANER]
    return {"cell": cell, "seed": seed, "t_end": round(w.t, 1), "orders_t": done_at, "laps_t": laps_at,
            "unfinished": done_at is None, "laps_unfinished": laps_at is None,
            "silent": silent, "shifts": shifts, "violations": [f"{v.code} {v.detail}"[:160] for v in w.violations],
            "min_gap": round(gap, 4), "lines_lost": codes.count("CLEAN_LINE_SKIPPED") + codes.count("CLEAN_SKIPPED"),
            "covered": [d.split("covered ")[1].split()[0] for _, r, c, d in ev if c == "CLEAN_LAP_DONE"],
            "digest": hashlib.sha1(repr(ev).encode()).hexdigest()[:12],
            "events": [e for e in ev if e[1] == CLEANER]}


def report(runs):
    out = ["| 칸 | seed | 어긋나 선 자리(줄: 목표까지 → 선 뒤 거리 m) | 소리 없는 멈춤(시작 s, 길이 s, 자리) | 판 끝 s | 주문 끝 s | 청소 끝 s "
           "| 위반 | 최소 거리 m | 넘긴 줄 | 바퀴별 덮은 비율 |", "|" + "---|" * 11]
    for r in runs:
        out.append(f"| {r['cell']} | {r['seed']} | " + ", ".join(f"{k}: {d} → {g}" for _, k, d, g in r["shifts"])
                   + " | " + ", ".join(f"{a}, {b}, ({x}, {y})" for a, b, x, y, _ in r["silent"])
                   + f" | {r['t_end']} | {r['orders_t'] and round(r['orders_t'], 1)} | {r['laps_t'] and round(r['laps_t'], 1)} "
                   f"| {len(r['violations'])} | {r['min_gap']} | {r['lines_lost']} | {' · '.join(r['covered'])} |")
    return "\n".join(out)


def judge(off, on, name):
    def total(rs, f):
        return sum(f(r) for r in rs)
    s0, s1 = total(off, lambda r: len(r["silent"])), total(on, lambda r: len(r["silent"]))
    u0, u1 = total(off, lambda r: r["unfinished"]), total(on, lambda r: r["unfinished"])
    kind = {r["seed"]: {v.split()[0] for v in r["violations"]} for r in off}
    new = [(r["seed"], v) for r in on for v in r["violations"] if v.split()[0] not in kind[r["seed"]]]
    t0, t1 = statistics.mean(r["t_end"] for r in off), statistics.mean(r["t_end"] for r in on)
    checks = [("1. 소리 없는 멈춤이 줄어듦", f"{s0} → {s1}", s1 < s0),
              ("2. 못 끝낸 주문이 늘지 않음(2√합 안)", f"{u0} → {u1}", u1 - u0 <= 2 * math.sqrt(u0 + u1)),
              ("3. 새 위반 0", f"{len(new)} {new[:4] if new else ''}", not new),
              ("4. 판이 끝난 시각 +20 % 안", f"{t0:.1f} → {t1:.1f} s ({(t1 / t0 - 1) * 100:+.1f} %)", t1 <= 1.2 * t0)]
    return "\n".join([f"{name}", *(f"- {a}: {b}: {'통과' if ok else '미달'}" for a, b, ok in checks),
                      f"- 판정: {'통과' if all(ok for *_, ok in checks) else '미달'}"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cells", default="off,na,da")
    ap.add_argument("--seeds", default="221-225")
    ap.add_argument("--orders", type=int, default=3)
    ap.add_argument("--at", default="none")
    ap.add_argument("--limit", type=float, default=900)
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--no-shift", action="store_true")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--out")
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    at = tuple(float(v) for v in a.at.split(",")) if a.at != "none" else None
    over = {k: json.loads(v) for k, v in (s.split("=", 1) for s in a.set)}
    tasks = [(c, s, a.orders, at, over, not a.no_shift, a.limit) for c in a.cells.split(",")
             for s in range(int(lo), int(hi or lo) + 1)]
    with ProcessPoolExecutor(a.jobs) as ex:
        runs = list(ex.map(run, tasks))
    text, by = report(runs), {c: [r for r in runs if r["cell"] == c] for c in a.cells.split(",")}
    for c in by:
        if c != "off" and by.get("off"):
            text += "\n\n" + judge(by["off"], by[c], {"na": "(나) 멀어지는 쪽 빼기", "da": "(다) 목표를 밖으로"}[c])
    print(text)
    if a.out:
        out = HERE / a.out
        out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
        out.with_suffix(".json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
