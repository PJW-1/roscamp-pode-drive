"""끔(지금, 잠금만) 대 켬(1 짧은 합류 감속 + 2 청소 줄 고르기) 헤드리스 A/B. 장면은 ../eta_time_plan/run_plan.py와 같다.

    python3 results/2026-12-16/eta_time_plan2/run_plan2.py --seeds 211-220 --jobs 4 --out decide
"""
from __future__ import annotations

import argparse
import json
import math
import random
import re
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "pc/fleet_core"), str(ROOT / "sim/fake_robots"), str(HERE.parent / "eta_time_plan")]

import run_plan as base  # noqa: E402  (장면 상수: 로봇 자리, 도킹 시간, 한도)

PACE, HOLD = {"merge_slowdown": True}, {"clean_hold_eta": True}
OFF, ON = "끔", "켬"
CELLS = {OFF: {}, ON: {**PACE, **HOLD}, "1만": PACE, "2만": HOLD}
CODES = ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED",
         "CLEAN_LINE_AHEAD", "CLEAN_GAP", "MERGE_SLOWDOWN")
_LAP = re.compile(r"^lap (\d+)")


def run(task) -> dict:
    from fake_robots.world.world import ZoneWorld
    cell, seed, extra = task
    w = ZoneWorld(layout="v7", seed=seed, robots=dict(base.ROBOTS), cleaners=(base.CLEANER,), rng_per_robot=True,
                  dock_s=base.DOCK_S, overrides={**CELLS[cell], **(extra if cell != OFF else {})})
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = base.DOCK_S * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(
            1.0 - base.DOCK_SPREAD, 1.0 + base.DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    job, me = w.traffic._cleaners[base.CLEANER], w.traffic._robots[base.CLEANER]
    last, still = {n: (r.x, r.y, r.yaw) for n, r in w.robots.items()}, {}
    stops, dock_wait, line_wait, gap = 0, 0.0, 0.0, math.inf
    ended = lap = cover = None
    while w.t < base.LIMIT_S and (ended is None or lap is None):
        before = len(w.events)
        w.step()
        # 줄 앞에서 선 시간: 첫 바퀴에서 맨 앞 줄을 기다리며 goal 없이 선 시간
        if (lap is None and job.lap == 1 and job.goal_id is None and me.goal is None and job.queue
                and job.wait_since is not None and job.wait_line == job.queue[0]):
            line_wait += w.dt
        for n in base.TRANSPORTS:
            r, view = w.robots[n], w.traffic.robot_view(n)
            x, y, yaw = last[n]
            last[n] = (r.x, r.y, r.yaw)
            stands = (math.dist((x, y), r.pose) < base.STILL_MPS * w.dt
                      and abs(math.remainder(r.yaw - yaw, math.tau)) < base.STILL_RPS * w.dt)
            docking = r.run is not None and r.run.kind == "dock"
            if ended is None and stands and view["state"] in ("TO_WORK", "TO_OUTBOUND") and not docking:
                dock_wait += w.dt
            if ended is None and stands and not docking and view.get("route"):
                still[n] = still.get(n, 0.0) + w.dt
                stops += still[n] - w.dt <= base.STOP_S < still[n]
            else:
                still[n] = 0.0
            for o in w.robots.values():
                if o.name != n:
                    gap = min(gap, math.dist(r.pose, o.pose))
        if ended is None and w.orders_done():
            ended = w.t
        if lap is None:
            done = next(((t, e) for t, e in w.events[before:] if e.code == "CLEAN_LAP_DONE"), None)
            if done is not None:
                lap, cover = done[0], done[1].detail
    codes = Counter(e.code for t, e in w.events)
    first = Counter(e.code for t, e in w.events if lap is None or t <= lap)
    left = sum(float(m[1]) for t, e in w.events if e.code == "CLEAN_GAP" and (lap is None or t <= lap)
               and (m := re.search(r", ([\d.]+) m left", e.detail)))
    return {"cell": cell, "seed": seed, "orders_end": ended, "shipped": w.central.finished,
            "line_wait_s": round(line_wait, 1), "lap_s": lap, "lap_note": cover, "gap_m": round(left, 3),
            "stops": stops, "dock_wait_s": round(dock_wait, 1),
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "guard_stops": w.guard_stops, "min_gap": round(gap, 4),
            "codes": {c: codes[c] for c in CODES}, "first_lap": {c: first[c] for c in CODES}}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="211-220")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="decide")
    ap.add_argument("--set", default="{}", help="개발 확인용 값(JSON), 끔 칸에는 넣지 않는다")
    args = ap.parse_args()
    lo, hi = map(int, args.seeds.split("-"))
    tasks = [(c, s, json.loads(args.set)) for c in CELLS for s in range(lo, hi + 1)]
    with ProcessPoolExecutor(args.jobs) as pool:
        done = list(pool.map(run, tasks))
    (HERE / f"{args.out}.json").write_text(json.dumps(done, ensure_ascii=False, indent=1), encoding="utf-8")
    from report import report
    text = report(done)
    (HERE / f"{args.out}.md").write_text(text + "\n", encoding="utf-8")
    print(text)
