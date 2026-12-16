"""잠금만 대 잠금 + 시간 계획 헤드리스 A/B.

    python3 results/2026-12-16/eta_time_plan/run_plan.py --seeds 201-210 --jobs 9 --out decide
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "pc/fleet_core"), str(ROOT / "sim/fake_robots")]

CLEANER = "pode3"
ROBOTS = {"pode1": "P-2", "pode2": "P-3", CLEANER: "P-1"}
TRANSPORTS = ("pode1", "pode2")
YIELD, PACE = {"clean_yield_eta_s": 10.0}, {"merge_slowdown": True}
CELLS = {"잠금만": {}, "잠금 + 시간 계획": {**YIELD, **PACE}, "청소 비키기만": YIELD, "합류 감속만": PACE}
DOCK_S, DOCK_SPREAD = 26.0, 0.15  # 실물 W 도킹 26.3 s(12-14 8단계), 도킹마다 ±15 %
LIMIT_S, STALL_S = 900.0, 120.0
STILL_MPS, STILL_RPS, STOP_S = 0.01, 0.05, 0.5


def run(task) -> dict:
    from fake_robots.world.world import ZoneWorld
    cell, seed = task
    w = ZoneWorld(layout="v7", seed=seed, robots=dict(ROBOTS), cleaners=(CLEANER,), rng_per_robot=True,
                  dock_s=DOCK_S, overrides=dict(CELLS[cell]))
    # 도킹 시간 흔들림: 로봇의 몇 번째 도킹인지로만 정해 칸끼리 같다
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = DOCK_S * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(
            1.0 - DOCK_SPREAD, 1.0 + DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    last, still = {n: (r.x, r.y, r.yaw) for n, r in w.robots.items()}, {}
    stops, waits, gap = 0, Counter(), math.inf
    ended = lap = None
    while w.t < LIMIT_S and (ended is None or lap is None):
        w.step()
        for n in TRANSPORTS:
            r, view = w.robots[n], w.traffic.robot_view(n)
            x, y, yaw = last[n]
            last[n] = (r.x, r.y, r.yaw)
            stands = (math.dist((x, y), r.pose) < STILL_MPS * w.dt
                      and abs(math.remainder(r.yaw - yaw, math.tau)) < STILL_RPS * w.dt)
            docking = r.run is not None and r.run.kind == "dock"
            bound = view["state"] in ("TO_WORK", "TO_OUTBOUND") and not docking
            if ended is None and stands and bound:
                waits["길 위" if view.get("route") else "길 없이"] += w.dt
            if ended is None and stands and not docking and view.get("route"):
                still[n] = still.get(n, 0.0) + w.dt
                stops += still[n] - w.dt <= STOP_S < still[n]
            else:
                still[n] = 0.0
            for o in w.robots.values():
                if o.name != n:
                    gap = min(gap, math.dist(r.pose, o.pose))
        if ended is None and w.orders_done():
            ended = w.t
        if lap is None:
            lap = next((t for t, e in w.events if e.code == "CLEAN_LAP_DONE"), None)
    codes = Counter(e.code for _, e in w.events)
    return {"cell": cell, "seed": seed, "orders_end": ended, "shipped": w.central.finished, "stops": stops,
            "wait_s": round(sum(waits.values()), 1), "wait_by": {k: round(v, 1) for k, v in waits.items()},
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "guard_stops": w.guard_stops, "min_gap": round(gap, 4), "lap_s": lap,
            "codes": {c: codes[c] for c in ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED",
                                            "MERGE_SLOWDOWN", "BLOCKED_WAIT")}}


def mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else math.nan


def rate(r):
    return 0.0 if r["orders_end"] is None else r["shipped"] / (r["orders_end"] / 60.0)


def report(runs) -> str:
    seeds = sorted({r["seed"] for r in runs})
    by = {(r["cell"], r["seed"]): r for r in runs}
    rows = ["| 칸 | 완전 정지(회/판) | 구역 앞 기다림(s/판) | 길 위 / 길 없이(s) | 주문/분 | 위반(그중 I5_STANDING) | 몸 닿기 직전 멈춤 | 주문 못 끝낸 판 "
            "| 최소 거리(m) | 첫 바퀴(s) | 비키기 / 집으로 / 줄 미룸 / 줄 넘김 | 감속 |", "|" + "---|" * 12]
    for cell in CELLS:
        q = [by[cell, s] for s in seeds]
        c = [sum(r["codes"][k] for r in q) for k in ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LINE_DEFERRED",
                                                    "CLEAN_LINE_SKIPPED", "MERGE_SLOWDOWN")]
        rows.append(f"| {cell} | {mean([r['stops'] for r in q]):.2f} | {mean([r['wait_s'] for r in q]):.2f} "
                    f"| {mean([r['wait_by'].get('길 위', 0.0) for r in q]):.1f} / "
                    f"{mean([r['wait_by'].get('길 없이', 0.0) for r in q]):.1f} | {mean([rate(r) for r in q]):.4f} "
                    f"| {sum(len(r['violations']) for r in q)} ({sum(v.startswith('I5') for r in q for v in r['violations'])}) "
                    f"| {sum(r['guard_stops'] for r in q)} "
                    f"| {sum(r['orders_end'] is None or r['shipped'] < 6 for r in q)} | {min(r['min_gap'] for r in q):.4f} "
                    f"| {mean([r['lap_s'] for r in q]):.1f} | {c[0]} / {c[1]} / {c[2]} / {c[3]} | {c[4]} |")
    rows.append("\n짝지은 차이(칸 − 잠금만, 평균 ± 표준오차):\n")
    for cell in list(CELLS)[1:]:
        out = []
        for name, f in (("완전 정지", lambda r: r["stops"]), ("기다림 s", lambda r: r["wait_s"]), ("주문/분", rate)):
            d = [f(by[cell, s]) - f(by["잠금만", s]) for s in seeds]
            sd = math.sqrt(sum((x - mean(d)) ** 2 for x in d) / (len(d) - 1)) if len(d) > 1 else math.nan
            out.append(f"{name} {mean(d):+.4f} ± {sd / math.sqrt(len(d)):.4f}")
        rows.append(f"- {cell}: " + ", ".join(out))
    off, on = ([by[c, s] for s in seeds] for c in ("잠금만", "잠금 + 시간 계획"))
    checks = [("완전 정지 또는 기다림이 줄어듦", sum(r["stops"] for r in on) < sum(r["stops"] for r in off)
               or sum(r["wait_s"] for r in on) < sum(r["wait_s"] for r in off)),
              ("주문/분이 줄지 않음", mean([rate(r) for r in on]) >= mean([rate(r) for r in off])),
              ("접촉 · 위반 0", not any(r["violations"] or r["guard_stops"] for r in on))]
    rows.append("")
    rows += [f"- {name}: {'통과' if ok else '미달'}" for name, ok in checks]
    rows.append(f"- **판정: {'합격' if all(ok for _, ok in checks) else '미달'}**")
    return "\n".join(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="201-210")
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="decide")
    args = ap.parse_args()
    lo, hi = map(int, args.seeds.split("-"))
    tasks = [(c, s) for c in CELLS for s in range(lo, hi + 1)]
    with ProcessPoolExecutor(args.jobs) as pool:
        done = list(pool.map(run, tasks))
    (HERE / f"{args.out}.json").write_text(json.dumps(done, ensure_ascii=False, indent=1), encoding="utf-8")
    text = report(done)
    (HERE / f"{args.out}.md").write_text(text + "\n", encoding="utf-8")
    print(text)
