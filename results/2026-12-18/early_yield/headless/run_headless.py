#!/usr/bin/env python3
"""닿기 전 양보(early_yield)의 헤드리스 판: 실물 설정(real_1217.conf) 위에서 가짜 로봇의 로봇단 양보 흉내
(local_yield)를 켠 채 early_yield 끔 · 켬을 같은 seed로 견준다. 관제 파라미터는 두 칸이 같다.

    python results/2026-12-18/early_yield/headless/run_headless.py --seeds 900-901 --out dev   # 도구 확인(판정 아님)
    python results/2026-12-18/early_yield/headless/run_headless.py --report dev                # 저장한 결과로 표만

장면은 results/2026-12-18/yield_stall/run_headless.py(fix/yield-stall-2026-12-18)와 같다: gz_v7 시나리오
(주문 8건, 운반 2 + 청소 1), 도킹 3 s 또는 26 s(로봇의 몇 번째 도킹인지로 ±15 %), 1500 s 제한, 청소 1바퀴.
관제 파라미터는 make_profile.sh가 real_1217.conf로 만든 profile.yaml이다(WSL에서 만든다).
"""
from __future__ import annotations

import argparse
import json
import math
import random
import re
import statistics as st
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pc/fleet_core"), str(ROOT / "sim/fake_robots"),
                str(ROOT / "pode/pode_fsm")]

CLEANER = "pode3"
OFF, ON = "끔", "켬"
CELLS = {OFF: False, ON: True}  # early_yield
DOCKS = (3.0, 26.0)
DOCK_SPREAD, LIMIT_S = 0.15, 1500.0
LAP = re.compile(r"lap 1 in ([\d.]+) s")
REASONS = ("clear", "limit", "drop")


def profile():
    from fleet_core.common.params import load_params
    return load_params(HERE / "profile.yaml")


def scenario():
    s = yaml.safe_load((ROOT / "sim/fleet_gz_sim/scenarios/gz_v7.yaml").read_text(encoding="utf-8"))
    stock = Counter()
    for arm in s["stock"].values():
        stock.update(arm)
    return {"robots": {n: r["start"] for n, r in s["robots"].items()}, "orders": s["orders"], "stock": dict(stock),
            "arm_s_per_item": s["arm"]["seconds_per_item"], "swap_step_s": s["arm"]["swap_seconds"] / 2}


def run(cell: str, seed: int, dock_s: float) -> dict:
    import clean_share_sweep as cs
    from fake_robots.world.local_yield import WAIT
    from fake_robots.world.world import ZoneWorld
    from pode_fsm.params import FsmParams

    began, scene = time.monotonic(), scenario()
    w = ZoneWorld(layout="v7", seed=seed, params=profile(), robots=dict(scene["robots"]),
                  cleaners=(CLEANER,), rng_per_robot=True, orders=[dict(o) for o in scene["orders"]],
                  stock=dict(scene["stock"]), arm_s_per_item=scene["arm_s_per_item"],
                  swap_step_s=scene["swap_step_s"], dock_s=dock_s, local_yield=True,
                  fsm_params=FsmParams(early_yield=CELLS[cell]))
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = dock_s * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(1 - DOCK_SPREAD, 1 + DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    stall, start = Counter(), w.ladder._maybe_start

    def counted(ctx, robot, ladder, leaf, was_blocked):  # 기존 정체 양보(WAIT 시작) 세기
        start(ctx, robot, ladder, leaf, was_blocked)
        if ladder.step == WAIT:
            stall[robot.name] += 1

    w.ladder._maybe_start = counted
    x0, y0, x1, y1 = w.site.bounds()
    res = 0.025  # 물체 없는 비용 지도(clean_avoid가 켜져 있어 1 s마다 넣는다)
    empty = (res, x0 - 0.05, y0 - 0.05, math.ceil((x1 - x0 + 0.1) / res), math.ceil((y1 - y0 + 0.1) / res), [])
    at = {o["id"]: o["at_s"] for o in scene["orders"]}
    feed, orders_end, lap, order_s, seen = 0.0, None, None, {}, 0
    min_centre, touch = math.inf, 0
    while w.t < LIMIT_S and (orders_end is None or lap is None):
        if w.t >= feed:
            w.manager.on_costmap(CLEANER, *empty)
            feed = w.t + 1.0
        w.step()
        for rep in w.central.reports[len(order_s):]:
            order_s[rep.order_id] = (round(w.t - at[rep.order_id], 1), rep.status)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if lap is None:
            lap = next((e.detail for _, e in w.events[seen:] if e.code == "CLEAN_LAP_DONE"), None)
            seen = len(w.events)
        names = list(w.robots)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                p, q = w.robots[a], w.robots[b]
                gap = math.dist(p.pose, q.pose)
                min_centre = min(min_centre, gap)
                if gap < 0.35:
                    touch += cs.body_gap((p.x, p.y, p.yaw), (q.x, q.y, q.yaw)) <= 0
    m = LAP.match(lap or "")
    limit = {i: (LIMIT_S - at[i], "못 끝냄") for i in at if i not in order_s}
    early = w.ladder.early_log
    return {"cell": cell, "seed": seed, "dock_s": dock_s, "t_end": w.t, "wall_s": round(time.monotonic() - began, 1),
            "orders_end": orders_end, "shipped": sum(s == "SHIPPED" for _, s in order_s.values()),
            "orders": len(at), "order_s": {**order_s, **limit}, "lap_s": float(m[1]) if m else None,
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "guard_stops": w.guard_stops, "touch_steps": touch, "min_centre": round(min_centre, 4),
            "isolated": [e.detail for _, e in w.events if e.code == "ROBOT_ISOLATED"],
            "early_stops": sum(e[3] == "stop" for e in early),
            "early_go": {k: sum(e[3] == k for e in early) for k in REASONS},
            "early_stood_s": round(sum(w.ladder.early_stood_s.values()), 1),
            "early_log": [[round(e[0], 1), *e[1:]] for e in early],
            "stall_waits": sum(stall.values())}


# ---- 표 ----
SUMS = [("접촉(직전 멈춤 + 겹친 걸음)", lambda r: r["guard_stops"] + r["touch_steps"]),
        ("격리(ROBOT_ISOLATED)", lambda r: len(r["isolated"])), ("위반", lambda r: len(r["violations"])),
        ("출고", lambda r: r["shipped"]), ("주문 못 끝낸 판", lambda r: r["orders_end"] is None),
        ("이른 양보 서기", lambda r: r["early_stops"]),
        *[(f"다시 가기 {k}", lambda r, k=k: r["early_go"][k]) for k in REASONS],
        ("정체 양보 WAIT 시작", lambda r: r["stall_waits"])]


def order_mean(r):
    return st.mean(s for s, _ in r["order_s"].values())


MEANS = [("주문 시간 평균(s)", order_mean, 1), ("주문 다 끝난 때(s)", lambda r: r["orders_end"] or LIMIT_S, 1),
         ("끝난 시각(s)", lambda r: r["t_end"], 1), ("이른 양보 선 시간 합(s)", lambda r: r["early_stood_s"], 1)]


def paired(on, off, f):
    d = [f(a) - f(b) for a, b in zip(on, off, strict=True)]
    return st.mean(d), (st.stdev(d) / math.sqrt(len(d)) if len(d) > 1 else math.nan)


def report(runs, seeds=None) -> str:
    by = {(r["cell"], r["seed"], r["dock_s"]): r for r in runs}
    seeds = sorted(seeds or {r["seed"] for r in runs})
    keys = [(s, d) for d in DOCKS for s in seeds]
    full = {c: [by[c, s, d] for s, d in keys if (c, s, d) in by] for c in CELLS}
    pairs = [(by[ON, s, d], by[OFF, s, d]) for s, d in keys if (ON, s, d) in by and (OFF, s, d) in by]
    rows = [f"seed {seeds[0]} ~ {seeds[-1]}, 도킹 {' · '.join(f'{d:g}' for d in DOCKS)} s(±{DOCK_SPREAD:.0%}), "
            f"칸 끔 · 켬, 짝 {len(pairs)}", "",
            "| 잰 것 | " + " | ".join(f"{c} 합 / 평균({len(full[c])}판)" for c in CELLS) + " | 짝 차이 켬 − 끔(평균 ± SE) |",
            "|---|---|---|---|"]
    on, off = (list(x) for x in zip(*pairs, strict=True)) if pairs else ([], [])
    for name, f in SUMS:
        cells = [f"{sum(map(f, full[c]))} / {st.mean(map(f, full[c])):.2f}" if full[c] else "-" for c in CELLS]
        diff = "{:+.3f} ± {:.3f}".format(*paired(on, off, f)) if pairs else "-"
        rows.append(f"| {name} | " + " | ".join(cells) + f" | {diff} |")
    for name, f, n in MEANS:
        cells = [f"- / {st.mean(map(f, full[c])):.{n}f}" if full[c] else "-" for c in CELLS]
        diff = "{:+.2f} ± {:.2f}".format(*paired(on, off, f)) if pairs else "-"
        rows.append(f"| {name} | " + " | ".join(cells) + f" | {diff} |")
    if pairs:
        ratio = st.mean(map(order_mean, on)) / st.mean(map(order_mean, off))
        rows += ["", f"주문 시간 평균의 비(켬 / 끔, 짝 {len(pairs)}): {ratio:.3f}"]
    for c in CELLS:
        rows += [f"- {c} 위반(seed {r['seed']}, 도킹 {r['dock_s']:g} s): {v}" for r in full[c] for v in r["violations"]]
        rows += [f"- {c} 격리(seed {r['seed']}, 도킹 {r['dock_s']:g} s): {v}" for r in full[c] for v in r["isolated"]]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="900-901")
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--docks", nargs="+", type=float, default=list(DOCKS))
    ap.add_argument("--out", default="dev")
    ap.add_argument("--report")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    name = args.report or args.out
    log = HERE / f"headless_{name}.jsonl"
    runs = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    lo, _, hi = args.seeds.partition("-")
    seeds = list(range(int(lo), int(hi or lo) + 1))
    if not args.report:
        have = {(r["cell"], r["seed"], r["dock_s"]) for r in runs}
        todo = [(c, s, d) for d in args.docks for s in seeds for c in args.cells if (c, s, d) not in have]
        with ProcessPoolExecutor(args.jobs) as pool:
            jobs = {pool.submit(run, *k): k for k in todo}
            for fut in as_completed(jobs):
                r = fut.result()
                runs.append(r)
                with log.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
                print(f"{r['cell']} seed {r['seed']} 도킹 {r['dock_s']:g}: 접촉 {r['guard_stops'] + r['touch_steps']}, "
                      f"격리 {len(r['isolated'])}, 위반 {len(r['violations'])}, 출고 {r['shipped']}/{r['orders']}, "
                      f"주문 끝 {r['orders_end']}, 이른 서기 {r['early_stops']} {r['early_go']}, "
                      f"정체 WAIT {r['stall_waits']}, 벽시계 {r['wall_s']} s", flush=True)
    text = report(runs, seeds)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
