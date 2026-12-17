"""D14 헤드리스 판: 남쪽 통로만 닦는 장면에서 clean_conflict hold · predict를 같은 seed로 돌린다.

    python3 results/2026-12-17/clean_small/d14/run_south.py --out round1
    python3 results/2026-12-17/clean_small/d14/run_south.py --cells hold --seeds 1-10 --out /tmp/dev

장면과 세는 법은 같은 폴더 README의 "판 전 기준"에 있다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import statistics
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get("CODE", HERE.parents[3]))  # 다른 작업 폴더의 코드로 돌려 볼 때
sys.path[:0] = [str(REPO / p) for p in ("tools", "pc/fleet_core", "sim/fake_robots", "results/2026-12-16/clean_nav2_avoid")]
import run_scenes as rs  # noqa: E402

CLEANER, SOUTH, LIMIT_S, STALL_S = "pode3", (9, 10, 11, 12, 13), 1800.0, 90.0
# 실물 데모(demo_1214.conf)의 관제 스위치
DEMO = {"clean_avoid": True, "clean_route_legs": True, "clean_skip_parked": True, "clean_nav2_avoid": True,
        "clean_trim_parked": True, "clean_avoid_remember": True}
CELLS = {"hold": {}, "predict": {"clean_conflict": "predict"}}
KEPT = ("CLEAN_STUCK", "CLEAN_HOME", "CLEAN_YIELD", "CLEAN_LINE_LATER", "CLEAN_LINE_WAIT", "CLEAN_LINE_SKIPPED",
        "CLEAN_LINE_DEFERRED", "CLEAN_LAP_DONE")


def run(task):
    cell, seed, laps, orders, over = task
    from fake_robots.world.stations import six_orders
    w = rs.world_class(None, [])(
        layout="v7", seed=seed, robots={"pode1": "P-2", "pode2": "P-3", CLEANER: "P-1"}, cleaners=(CLEANER,),
        orders=six_orders(count=orders), rng_per_robot=True,
        overrides={**DEMO, "clean_max_laps": laps, **over, **CELLS[cell]})
    job, seen, last, orders_end, laps_end, stalled, mine, gap = w.traffic._cleaners[CLEANER], 0, 0.0, None, None, None, [], math.inf
    while w.t < LIMIT_S and None in (orders_end, laps_end):
        w.step()
        new, seen = w.events[seen:], len(w.events)
        last = w.t if new else last
        if w.t - last > STALL_S:
            stalled = last
            break
        c = w.robots[CLEANER]
        gap = min(gap, *(math.dist((c.x, c.y), (w.robots[n].x, w.robots[n].y)) for n in ("pode1", "pode2")))
        for t, e in new:
            if e.robot != CLEANER:
                continue
            if e.code == "CLEAN_LAP_START":
                # 장면: 바퀴마다 남쪽 통로 줄만 닦는다
                job.queue = [k for k in job.queue if k in SOUTH]
            elif e.code == "CLEAN_LAPS_END":
                laps_end = t
            if e.code in KEPT:
                mine.append((round(t, 1), e.code, round(c.x, 3), round(c.y, 3), e.detail))
        if orders_end is None and w.orders_done():
            orders_end = w.t
    codes = Counter(m[1] for m in mine)
    return {"cell": cell, "seed": seed, "overrides": over, "t_end": round(w.t, 1), "orders_end": orders_end, "laps_end": laps_end,
            "stalled_at": stalled, "orders_left": 0 if w.orders_done() else 1, "stuck": codes["CLEAN_STUCK"],
            "violations": [f"{v.code} {v.robot} {v.t:.1f}" for v in w.violations], "guard_stops": w.guard_stops,
            "min_gap": round(gap, 4), "digest": hashlib.sha1(repr([(round(t, 2), e.robot, e.code, e.detail) for t, e in w.events]).encode()).hexdigest()[:12], "codes": dict(codes), "events": mine}


def span(text):
    a, _, b = text.partition("-")
    return list(range(int(a), int(b or a) + 1))


def report(runs):
    rows = ["| 칸 | seed | CLEAN_STUCK | 판이 끝난 시각 s | 주문 끝 s | 청소 끝 s | 못 끝낸 주문 있음 | 멈춤 | 위반 | 최소 중심 거리 m | 집으로 · 비키기 · 미룸 · 포기한 줄 |",
            "|" + "---|" * 11]
    for r in runs:
        c = r["codes"]
        rows.append(f"| {r['cell']} | {r['seed']} | {r['stuck']} | {r['t_end']} | {r['orders_end']} | {r['laps_end']} | {r['orders_left']} "
                    f"| {r['stalled_at']} | {len(r['violations'])} | {r['min_gap']} | "
                    + " · ".join(str(c.get(k, 0)) for k in ("CLEAN_HOME", "CLEAN_YIELD", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED")) + " |")
    rows.append("")
    for cell in dict.fromkeys(r["cell"] for r in runs):
        q = [r for r in runs if r["cell"] == cell]
        rows.append(f"- {cell}: {len(q)}판, CLEAN_STUCK {sum(r['stuck'] for r in q)}, 판 끝 평균 {statistics.mean(r['t_end'] for r in q):.1f} s, "
                    f"못 끝낸 주문이 있는 판 {sum(r['orders_left'] for r in q)}, 위반 {sum(len(r['violations']) for r in q)}")
    return "\n".join(rows)


def judge(runs):
    """판 전 기준 넷. 새 위반은 같은 seed의 hold 판에 없던 종류다."""
    by = {(r["cell"], r["seed"]): r for r in runs}
    off, on = ([r for r in runs if r["cell"] == c] for c in ("hold", "predict"))
    n = [sum(r["stuck"] for r in q) for q in (off, on)]
    left = [sum(r["orders_left"] for r in q) for q in (off, on)]
    fresh = [(r["seed"], v) for r in on for v in r["violations"]
             if v.split()[0] not in {x.split()[0] for x in by["hold", r["seed"]]["violations"]}]
    t = [statistics.mean(r["t_end"] for r in q) for q in (off, on)]
    rows = [(f"1. CLEAN_STUCK이 줄어듦: {n[0]} → {n[1]}", n[1] < n[0]),
            (f"2. 못 끝낸 주문이 늘지 않음(2√합 안): {left[0]} → {left[1]}", left[1] - left[0] <= 2 * math.sqrt(sum(left))),
            (f"3. 새 위반 0: {len(fresh)} {fresh or ''}", not fresh),
            (f"4. 판이 끝난 시각 +20 % 안: {t[0]:.1f} → {t[1]:.1f} s ({100 * (t[1] / t[0] - 1):+.1f} %)", t[1] <= 1.2 * t[0])]
    return "\n".join([f"- {text}: {'통과' if ok else '미달'}" for text, ok in rows]
                     + [f"- 판정: {'합격' if all(ok for _, ok in rows) else '미달'}"])


def main():
    import yaml
    ap = argparse.ArgumentParser()
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--seeds", type=span, default=span("211-215"))
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--orders", type=int, default=12)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", dest="sets")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="round1")
    args = ap.parse_args()
    over = {k: yaml.safe_load(v) for k, v in (x.split("=", 1) for x in args.sets)}
    with ProcessPoolExecutor(args.jobs) as pool:
        runs = list(pool.map(run, [(c, s, args.laps, args.orders, over) for c in args.cells for s in args.seeds]))
    text = report(runs) + ("\n\n" + judge(runs) if {"hold", "predict"} <= set(args.cells) else "")
    out = HERE / args.out
    out.with_suffix(".json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
