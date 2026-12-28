#!/usr/bin/env python3
"""길 값의 기다림을 예측값으로 바꾼 것(wait_from_eta)의 헤드리스 주문 판. ROS 없이 ZoneWorld로 돈다.

    python run.py --out verdict                                   # 판정: 바탕 칸 다섯 x 끔 · 켬 x seed 421 ~ 440
    python run.py --out dev --seeds 981-982 --cells "세 스위치 끔"   # 도구 확인(판정 아님)
    python run.py --report verdict                                # 저장한 판으로 표만
    python run.py --three --out three                             # 보조(기록만): 청소 없이 운반 3대

판정 seed는 421 ~ 440이다. 201 ~ 220, 301 ~ 330, 351 ~ 375, 401 ~ 420, 901 ~ 906, 981 ~ 993은 전에 썼으니 쓰지 않는다.
장면은 results/2026-12-28/eta_route_pace(가지 feat/eta-route-pace)의 run.py와 같다: gz_v7 시나리오(주문 8건, 운반 pode1 · pode2,
청소 pode3), 자세는 0.2 s마다 관제에 닿음, 도킹은 홀수 seed 3 s · 짝수 seed 26 s(도킹마다 ±15 %), 상한 1500 s.
주문이 다 끝나고 청소 첫 바퀴가 끝나야 멈춘다. 관제 파라미터는 make_profile.sh가 real_1217.conf로 만든 profile.yaml이다(WSL에서).
결과는 <out>/runs.jsonl(판마다 한 줄, 있는 판은 건너뜀)과 <out>/tables.md. 판정 규칙은 measure.py의 judge.

재는 법(모두 세계의 참 상태, 칸마다 같음):
- 구역 앞 기다림: 운반 로봇의 단계가 TO_WORK · TO_OUTBOUND이고, 참 자세가 서 있고(0.01 m/s · 0.05 rad/s 아래),
  goal이 없거나 주문이 base 끝에서 기다리는 시간. 도킹한 채 떠날 허락을 기다리는 것도 넣고 docked로 따로 적는다.
  goal이 있는데 앞이 막혀 선 시간은 blocked_s로 따로 적는다. 둘 다 주문이 다 끝날 때까지만 센다.
- 완전히 멈춤: 2 cm 넘게 달린 뒤 0.5 s 넘게 섬(TO_WORK · TO_OUTBOUND · TO_PARK, 도킹 중은 뺌, 주문이 끝날 때까지).
- 예상한 기다림과 실제 기다림: waitlog.py. 재는 것이 관제의 명령을 바꾸지 않는다(--plain으로 견줄 수 있다).
- 접촉 묶음: 로봇 쌍마다 몸 사각형이 겹치거나 세계가 닿기 직전에 세운 걸음을 1 s 안이면 하나로 묶어 센 수.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import re
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import fields
from itertools import combinations
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path[:0] = [str(HERE), str(ROOT / "pc/fleet_core"), str(ROOT / "sim/fake_robots")]

import measure as ms  # noqa: E402
from waitlog import WaitLog  # noqa: E402

PROFILE = HERE / "profile.yaml"
TRANSPORTS, CLEANER = ("pode1", "pode2"), "pode3"
POSE_EVERY = 2  # 자세가 관제에 닿는 걸음 간격(0.1 s 걸음 x 2)
DOCK_SPREAD, LIMIT_S = 0.15, 1500.0
LAP = re.compile(r"lap 1 in ([\d.]+) s: (\d+)/(\d+) lines")
SEEKING = ("TO_WORK", "TO_OUTBOUND")


def dock_s_of(seed: int) -> float:
    return 3.0 if seed % 2 else 26.0


def unknown_keys(cells) -> list[str]:
    """칸이 켜는 키 가운데 이 트리의 FleetParams에 없는 것."""
    from fleet_core.common.params import FleetParams
    known = {f.name for f in fields(FleetParams)}
    return sorted(({k for c in cells for k in ms.CELLS[c]} | {"wait_from_eta"}) - known)


def profile_sha() -> str:
    return hashlib.sha1(PROFILE.read_bytes().replace(b"\r\n", b"\n")).hexdigest()[:12]


def scenario() -> dict:
    s = yaml.safe_load((ROOT / "sim/fleet_gz_sim/scenarios/gz_v7.yaml").read_text(encoding="utf-8"))
    stock = Counter()
    for arm in s["stock"].values():
        stock.update(arm)
    return {"robots": {n: r["start"] for n, r in s["robots"].items()}, "orders": s["orders"], "stock": dict(stock),
            "arm_s_per_item": s["arm"]["seconds_per_item"], "swap_step_s": s["arm"]["swap_seconds"] / 2}


def slow_poses(w) -> None:
    """로봇 자세 보고를 POSE_EVERY 걸음마다만 관제에 넘긴다(로봇마다 걸음을 엇갈림)."""
    for i, name in enumerate(w.robots):
        line = w._lines[name]

        def push(t, item, _push=line.push, i=i):
            if (round(t * 10) + i) % POSE_EVERY == 0:
                _push(t, item)
        line.push = push


def make_world(cell: str, on: bool, seed: int, scene: dict, cleaners: tuple = (CLEANER,)):
    from fake_robots.world.world import ZoneWorld
    from fleet_core.common.params import load_params
    from fleet_core.manager import FleetManager
    dock_s = dock_s_of(seed)
    w = ZoneWorld(layout="v7", seed=seed, params=load_params(PROFILE), overrides={**ms.CELLS[cell], "wait_from_eta": on},
                  robots=dict(scene["robots"]), rng_per_robot=True,
                  manager_factory=lambda *args: FleetManager(*args, cleaners=cleaners),
                  orders=[dict(o) for o in scene["orders"]], stock=dict(scene["stock"]),
                  arm_s_per_item=scene["arm_s_per_item"], swap_step_s=scene["swap_step_s"], dock_s=dock_s)
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = dock_s * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(1 - DOCK_SPREAD, 1 + DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    slow_poses(w)
    return w


def run(cell: str, on: bool, seed: int, three: bool = False, plain: bool = False, keep: list | None = None) -> dict:
    """한 판. three면 청소 로봇 없이 셋 다 운반한다(보조). keep을 주면 끝난 세계를 거기에 넣는다(사건을 눈으로 볼 때)."""
    from fake_robots.world.order_run import OrderRun
    from fleet_core.coverage import covered_by

    began, scene = time.monotonic(), scenario()
    w = make_world(cell, on, seed, scene, () if three else (CLEANER,))
    movers = (*TRANSPORTS, CLEANER) if three else TRANSPORTS
    t = w.traffic
    log = None if plain else WaitLog(t, lambda: w.t)
    x0, y0, x1, y1 = w.site.bounds()
    res = 0.025  # 물체 없는 비용 지도(clean_avoid가 켜져 있어 1 s마다 넣는다)
    empty = (res, x0 - 0.05, y0 - 0.05, math.ceil((x1 - x0 + 0.1) / res), math.ceil((y1 - y0 + 0.1) / res), [])
    job, got = t._cleaners.get(CLEANER), t._robots[CLEANER]
    at = {o["id"]: o["at_s"] for o in scene["orders"]}
    q2 = w.site.node_pose("Q2")[:2]
    trips = {n: ms.Trips(scene["robots"][n], q2) for n in movers}
    stops = {n: ms.Stops() for n in movers}
    wait = {n: {"to_work": 0.0, "to_outbound": 0.0, "docked": 0.0} for n in movers}
    blocked = Counter()
    last = {n: (r.x, r.y, r.yaw) for n, r in w.robots.items()}
    feed, orders_end, lap, reports, seen, guards = 0.0, None, "" if three else None, {}, 0, 0
    touched = {pair: [] for pair in combinations(w.robots, 2)}  # 쌍 -> 접촉 걸음의 시각
    min_centre, min_body, touch, trails, trail, step_max = math.inf, math.inf, 0, [], [], 0.0
    while w.t < LIMIT_S and (orders_end is None or lap is None):
        if job is not None and w.t >= feed:
            w.manager.on_costmap(CLEANER, *empty)
            feed = w.t + 1.0
        t0 = time.perf_counter()
        w.step()
        step_max = max(step_max, time.perf_counter() - t0)
        for rep in w.central.reports[len(reports):]:
            reports[rep.order_id] = (w.t, rep.status)
        # 운반 로봇: 기다림 · 멈춤 · 지나간 길
        waiting = dict.fromkeys(movers, False)
        for n in movers:
            r, before, now = w.robots[n], last[n], (w.robots[n].x, w.robots[n].y, w.robots[n].yaw)
            last[n] = now
            trips[n].step(r.docked_at, now[:2])
            view, still = t.robot_view(n), ms.stands(before, now, w.dt)
            docking = r.run is not None and r.run.kind == "dock"
            sound = not docking and not view["fault"] and orders_end is None
            stops[n].step(still, math.dist(before[:2], now[:2]), w.dt,
                          sound and view["phase"] in (*SEEKING, "TO_PARK"))
            if still and sound and view["phase"] in SEEKING:
                if r.run is None or (isinstance(r.run, OrderRun) and r.run.waiting):
                    waiting[n] = True
                    wait[n][view["phase"].lower()] += w.dt
                    wait[n]["docked"] += w.dt if r.docked_at else 0.0
                else:
                    blocked[n] += w.dt
        if log is not None:
            log.step(waiting, w.dt)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        # 청소 로봇: 첫 바퀴에서 닦은 길
        if lap is None:
            if job.goal_id is not None and job.leg is not None and job.leg.kind in ("line", "detour"):
                if not trail or math.dist(trail[-1], (got.x, got.y)) >= 0.02:
                    trail.append((got.x, got.y))
            elif trail:
                trails.append(trail)
                trail = []
            lap = next((e.detail for _, e in w.events[seen:] if e.code == "CLEAN_LAP_DONE"), None)
            seen = len(w.events)
        # 로봇끼리 접촉
        centre = {(a, b): math.dist(w.robots[a].pose, w.robots[b].pose) for a, b in touched}
        hit_now = set()
        for (a, b), gap in centre.items():
            min_centre = min(min_centre, gap)
            if gap < 0.35:
                p, q = w.robots[a], w.robots[b]
                body = ms.body_gap((p.x, p.y, p.yaw), (q.x, q.y, q.yaw))
                min_body = min(min_body, body)
                if body <= 0:
                    touch += 1
                    hit_now.add((a, b))
        if w.guard_stops > guards:  # 세계는 누구 앞에서 세웠는지 알려 주지 않는다: 가장 가까운 쌍으로 본다
            guards = w.guard_stops
            hit_now.add(min(centre, key=centre.get))
        for pair in hit_now:
            touched[pair].append(w.t)
    if trail:
        trails.append(trail)
    plan = t._clean_plan
    hit = covered_by(plan.grid, plan.params, trails) if trails else None
    lines = f"{len(job.done)}/{len(job.segs)}" if job is not None else "-"
    m = LAP.match(lap or "")
    shipped = {i: when for i, (when, status) in reports.items() if status == "SHIPPED"}
    codes = Counter(e.code for _, e in w.events)

    def aisles(code):
        return dict(Counter(e.detail.split()[0].strip(",:") for _, e in w.events if e.code == code))

    if keep is not None:
        keep.append(w)
    sha = hashlib.sha256("\n".join(f"{at:.3f} {c!r}" for at, c in w.commands).encode()).hexdigest()[:16]
    return {"cell": cell, "on": on, "seed": seed, "three": three, "commands": len(w.commands), "sha": sha,
            "waits": log.samples if log else [], "ways_dropped": log.dropped if log else 0, "kept": log.kept if log else 0,
            "horizon": codes["HORIZON_CHANGED"], "standby_left": codes["STANDBY_LEFT"], "dock_s": dock_s_of(seed), "profile": profile_sha(), "t_end": w.t,
            "orders": len(at), "shipped": len(shipped),
            # 못 낸 주문은 상한까지 걸린 것으로 친다(1번 기준에서 이미 불합격)
            "order_s": {i: round(shipped.get(i, LIMIT_S) - at[i], 1) for i in at},
            "orders_end": orders_end, "ended_s": orders_end or LIMIT_S,
            "per_min": round(len(shipped) / (max(shipped.values()) / 60), 4) if shipped else 0.0,
            "guard_stops": w.guard_stops, "touch_steps": touch,
            "contacts": sum(ms.episodes(times) for times in touched.values()),
            "contact_at": {"-".join(p): [round(x, 1) for x in times] for p, times in touched.items() if times},
            "min_centre": round(min_centre, 4), "min_body": round(min_body, 4) if math.isfinite(min_body) else None,
            "isolated": [f"{e.robot} {when:.1f} {e.detail}" for when, e in w.events if e.code == "ROBOT_ISOLATED"],
            "violations": dict(Counter(v.code for v in w.violations)),
            "violation_text": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "zone_wait_s": round(sum(x["to_work"] + x["to_outbound"] for x in wait.values()), 1),
            "wait": {n: {k: round(v, 1) for k, v in x.items()} for n, x in wait.items()},
            "blocked_s": round(sum(blocked.values()), 1),
            "stops": sum(s.count for s in stops.values()), "stops_by": {n: s.count for n, s in stops.items()},
            "outbound": [lane for n in movers for lane in trips[n].outbound],
            "back": [{"robot": n, **b} for n in movers for b in trips[n].back],
            "aisle_chosen": aisles("AISLE_CHOSEN"), "aisle_changed": aisles("AISLE_CHANGED"),
            "slowdowns": codes["MERGE_SLOWDOWN"],
            "lap_s": float(m[1]) if m else None, "lines": f"{m[2]}/{m[3]}" if m else lines,
            "lap_text": lap, "covered": round(float((hit & plan.free).sum() / plan.free.sum()), 4) if hit is not None else 0.0,
            "wall_s": round(time.monotonic() - began, 1), "step_max_s": round(step_max, 4)}


def low_priority() -> None:
    if os.name == "nt":
        import ctypes
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = ctypes.c_void_p
        k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x4000)  # BELOW_NORMAL
    else:
        os.nice(10)


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="dev")
    ap.add_argument("--report", metavar="NAME", help="새로 돌지 않고 저장한 판으로 표만 만든다")
    ap.add_argument("--seeds", help="처음-끝(기본 421-440, --report는 저장한 seed 전부)")
    ap.add_argument("--cells", nargs="+", default=list(ms.CELLS), choices=list(ms.CELLS))
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--three", action="store_true", help="보조: 청소 로봇 없이 셋 다 운반한다(판정하지 않는다)")
    ap.add_argument("--plain", action="store_true", help="waitlog 없이 돈다(재는 것이 명령을 바꾸지 않는지 볼 때)")
    args = ap.parse_args()
    out = HERE / (args.report or args.out)
    log = out / "runs.jsonl"
    runs = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if args.report and not runs:
        sys.exit(f"저장한 판이 없다: {log}")
    if args.seeds or not args.report:
        lo, _, hi = (args.seeds or "421-440").partition("-")
        seeds = list(range(int(lo), int(hi or lo) + 1))
    else:
        seeds = sorted({r["seed"] for r in runs})
    failed = 0
    if not args.report:
        if bad := unknown_keys(args.cells):
            sys.exit(f"이 트리의 관제에 없는 파라미터: {', '.join(bad)}")
        if any((r["profile"], r["three"]) != (profile_sha(), args.three) for r in runs):
            sys.exit(f"{log}의 판은 다른 profile.yaml이나 다른 로봇 구성으로 돌았다. --out 이름을 바꾼다")
        out.mkdir(exist_ok=True)
        have = {(r["cell"], r["on"], r["seed"]) for r in runs}
        todo = [(c, on, s) for s in seeds for c in args.cells for on in (False, True) if (c, on, s) not in have]
        with ProcessPoolExecutor(args.workers, initializer=low_priority) as pool:
            jobs = {pool.submit(run, *k, args.three, args.plain): k for k in todo}
            for fut in as_completed(jobs):
                try:
                    r = fut.result()
                except Exception as exc:  # 한 판이 죽어도 나머지는 저장한다
                    failed += 1
                    print(f"{jobs[fut]} 실패: {exc!r}", flush=True)
                    continue
                runs.append(r)
                with log.open("a", encoding="utf-8", newline="\n") as f:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
                print(f"{r['cell']} {'켬' if r['on'] else '끔'} seed {r['seed']} 도킹 {r['dock_s']:g}: 주문 {r['shipped']}/{r['orders']} {r['orders_end']}, "
                      f"분당 {r['per_min']}, 접촉 {r['contacts']}, 기다림 {r['zone_wait_s']}, 멈춤 {r['stops']}, "
                      f"늦춤 {r['slowdowns']}, 바퀴 {r['lap_s']}, 벽시계 {r['wall_s']} s", flush=True)
    text = ms.report(runs, seeds)
    (out / "tables.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
