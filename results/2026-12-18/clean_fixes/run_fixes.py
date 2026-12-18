#!/usr/bin/env python3
"""관제 쪽 고침 다섯의 헤드리스 판: 실물 설정(real_1217.conf = 가장자리 끔 · 미리 서지 않기 켬 · 비킬 자리 빠르게 켬)
위에서 스위치마다 켬 · 끔을 같은 seed로 견준다. 운반 로봇 · 청소 로봇 자세는 0.2 s마다만 관제에 닿는다(실물 · Gazebo 흉내,
--pose-every 1이면 매 걸음). 기준은 README.md 3절.

    python results/2026-12-18/clean_fixes/run_fixes.py --out verdict                      # 판정(seed 351 ~ 370)
    python results/2026-12-18/clean_fixes/run_fixes.py --report verdict                   # 저장한 결과로 표 · 판정만
    python results/2026-12-18/clean_fixes/run_fixes.py --seeds 300 --cells 끔 --out dev    # 도구 확인(판정 아님)

장면 · 재는 것은 results/2026-12-17/clean_wait/run_wait.py(exp/clean-wait-2026-12-17)와 같다: gz_v7 시나리오
(주문 8건, 운반 2 + 청소 1), 도킹 3 s 또는 26 s(로봇의 몇 번째 도킹인지로 ±15 %), 1500 s 제한, 청소 1바퀴.
관제 파라미터는 make_profile.sh가 real_1217.conf로 만든 profile.yaml이다(WSL에서 만든다: 키트의 확인이 python3를 쓴다).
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
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core"),
                str(ROOT / "sim/fake_robots")]

CLEANER = "pode3"
OFF = "끔"
CELLS = {OFF: {}, "집 만남 켬": {"clean_home_meet": True},
         "되풀이 켬": {"clean_close_on_pose": True, "clean_close_margin_m": 0.03},
         "첫 점 켬": {"clean_conflict_skip_start": True}, "복귀 검사 켬": {"clean_rejoin_check": True},
         "띠 앞만 켬": {"clean_yield_band_ahead": True}, "여유 0 켬": {"clean_yield_margin_zero": True}}
SET = "켤 설정"
POSE_EVERY = 2  # 자세가 관제에 닿는 걸음 간격(0.1 s 걸음 x 2 = 0.2 s)
DOCKS = (3.0, 26.0)
DOCK_SPREAD, LIMIT_S = 0.15, 1500.0
LAP = re.compile(r"lap 1 in ([\d.]+) s: (\d+)/(\d+) lines")
SAFETY = {"접촉": lambda r: r["guard_stops"] + r["touch_steps"], "격리": lambda r: len(r["isolated"]),
          "위반": lambda r: len(r["violations"])}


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


def slow_poses(w, every: int) -> None:
    """로봇 자세 보고를 every 걸음마다만 관제에 넘긴다(로봇마다 걸음을 엇갈림). 실물 · Gazebo는 약 0.2 s마다 온다."""
    if every <= 1:
        return
    # 보고 줄(link.py)에 넣는 것만 거른다. 장애물 판단(discs) · 로봇 목록은 그대로 둔다
    for i, name in enumerate(w.robots):
        line = w._lines[name]

        def push(t, item, _push=line.push, i=i):
            if (round(t * 10) + i) % every == 0:
                _push(t, item)
        line.push = push


def run(cell: str, seed: int, dock_s: float, pose_every: int = POSE_EVERY, overrides: dict | None = None) -> dict:
    import clean_share_sweep as cs
    from fake_robots.world.world import ZoneWorld
    from fleet_core.coverage import covered_by
    from replay_check import flaps

    began, scene = time.monotonic(), scenario()
    w = ZoneWorld(layout="v7", seed=seed, params=profile(), overrides=dict(CELLS[cell] if overrides is None else overrides), robots=dict(scene["robots"]),
                  cleaners=(CLEANER,), rng_per_robot=True, orders=[dict(o) for o in scene["orders"]],
                  stock=dict(scene["stock"]), arm_s_per_item=scene["arm_s_per_item"],
                  swap_step_s=scene["swap_step_s"], dock_s=dock_s)
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = dock_s * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(1 - DOCK_SPREAD, 1 + DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    slow_poses(w, pose_every)
    t = w.traffic
    calls, real = [], t._clean_yield_leg

    def timed(m, other):
        t0 = time.perf_counter()
        leg = real(m, other)
        calls.append(time.perf_counter() - t0)
        return leg

    t._clean_yield_leg = timed
    x0, y0, x1, y1 = w.site.bounds()
    res = 0.025  # 물체 없는 비용 지도(clean_avoid가 켜져 있어 1 s마다 넣는다)
    empty = (res, x0 - 0.05, y0 - 0.05, math.ceil((x1 - x0 + 0.1) / res), math.ceil((y1 - y0 + 0.1) / res), [])
    job, got = t._cleaners[CLEANER], t._robots[CLEANER]
    at = {o["id"]: o["at_s"] for o in scene["orders"]}
    feed, orders_end, lap, order_s, seen = 0.0, None, None, {}, 0
    min_centre, min_body, touch, trails, trail, step_max = math.inf, math.inf, 0, [], [], 0.0
    home_stop_s = 0.0
    while w.t < LIMIT_S and (orders_end is None or lap is None):
        if w.t >= feed:
            w.manager.on_costmap(CLEANER, *empty)
            feed = w.t + 1.0
        t0 = time.perf_counter()
        w.step()
        step_max = max(step_max, time.perf_counter() - t0)
        if getattr(job, "home_met", ""):
            home_stop_s += 0.1
        for rep in w.central.reports[len(order_s):]:
            order_s[rep.order_id] = (round(w.t - at[rep.order_id], 1), rep.status)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if lap is None:
            if job.goal_id is not None and job.leg is not None and job.leg.kind in ("line", "detour"):
                if not trail or math.dist(trail[-1], (got.x, got.y)) >= 0.02:
                    trail.append((got.x, got.y))
            elif trail:
                trails.append(trail)
                trail = []
            lap = next((e.detail for _, e in w.events[seen:] if e.code == "CLEAN_LAP_DONE"), None)
            seen = len(w.events)
        names = list(w.robots)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                p, q = w.robots[a], w.robots[b]
                gap = math.dist(p.pose, q.pose)
                min_centre = min(min_centre, gap)
                if gap < 0.35:
                    body = cs.body_gap((p.x, p.y, p.yaw), (q.x, q.y, q.yaw))
                    min_body, touch = min(min_body, body), touch + (body <= 0)
    if trail:
        trails.append(trail)
    plan = t._clean_plan
    hit = covered_by(plan.grid, plan.params, trails) if trails else None
    m = LAP.match(lap or "")
    mine = [(round(at_, 2), e.robot, e.code, e.detail) for at_, e in w.events if e.robot == CLEANER]
    codes = Counter(c for _, _, c, _ in mine)
    limit = {i: (LIMIT_S - at[i], "못 끝냄") for i in at if i not in order_s}
    return {"cell": cell, "seed": seed, "dock_s": dock_s, "t_end": w.t, "wall_s": round(time.monotonic() - began, 1),
            "orders_end": orders_end, "shipped": sum(s == "SHIPPED" for _, s in order_s.values()),
            "orders": len(at), "order_s": {**order_s, **limit}, "lap_s": float(m[1]) if m else None,
            "lines": f"{m[2]}/{m[3]}" if m else f"{len(job.done)}/{len(job.segs)}",
            "covered": round(float((hit & plan.free).sum() / plan.free.sum()), 4) if hit is not None else 0.0,
            "codes": {c: codes[c] for c in ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_STUCK", "CLEAN_SENT",
                                            "CLEAN_DETOUR", "CLEAN_AVOID_RETRY", "CLEAN_AVOID_STOP")},
            "yield_calls": len(calls), "yield_max_s": round(max(calls, default=0.0), 4),
            "budget_cut": sum(c == "CLEAN_YIELD" and "stops looking" in d for _, _, c, d in mine),
            "flaps": len(flaps(mine)), "step_max_s": round(step_max, 4), "pose_every": pose_every,
            "home_stops": sum(c == "CLEAN_YIELD" and " on the way home: " in d and d.startswith("stops for")
                              for _, _, c, d in mine),
            "home_stop_s": round(home_stop_s, 1),
            "home_goes_on": sum(c == "CLEAN_YIELD" and d.startswith("goes on home") for _, _, c, d in mine),
            "skipped": sum(c in ("CLEAN_LINE_SKIPPED", "CLEAN_SKIPPED") for _, _, c, d in mine),
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "guard_stops": w.guard_stops, "touch_steps": touch, "min_centre": round(min_centre, 4),
            "min_body": round(min_body, 4) if math.isfinite(min_body) else None,
            "isolated": [e.detail for _, e in w.events if e.code == "ROBOT_ISOLATED"]}


# ---- 표와 판정 ----
def paired(on, off, f):
    d = [f(a) - f(b) for a, b in zip(on, off, strict=True)]
    return st.mean(d), (st.stdev(d) / math.sqrt(len(d)) if len(d) > 1 else math.nan)


def order_mean(r):
    return st.mean(s for s, _ in r["order_s"].values())


def kinds(runs) -> set:
    return {v.split()[0] for r in runs for v in r["violations"]}


def stopped(runs, cell) -> str:
    """켬 칸에서 같은 도킹 조건의 두 판이 같은 실패(접촉 · 격리)면 그 까닭. 끔은 견줄 바탕이라 멈추지 않는다."""
    if cell == OFF:
        return ""
    for dock in DOCKS:
        mine = [r for r in runs if r["cell"] == cell and r["dock_s"] == dock]
        for name in ("접촉", "격리"):
            if sum(SAFETY[name](r) > 0 for r in mine) >= 2:
                return f"도킹 {dock:g} s에서 {name} 두 판"
    return ""


def judge(on, off) -> list:
    out = []
    for name, f in SAFETY.items():
        mean, se = paired(on, off, f)
        ok = mean <= 0 if not se or math.isnan(se) else mean <= 2 * se
        out.append((f"{name}: 켬 − 끔 {mean:+.3f} ± {se:.3f}(판마다, 2SE 넘게 늘지 않음), 켬 합 {sum(map(f, on))} · 끔 합 {sum(map(f, off))}", ok))
    return out


def report(runs, verdict: bool, seeds=None) -> str:
    by = {(r["cell"], r["seed"], r["dock_s"]): r for r in runs}
    seeds = sorted(seeds or {r["seed"] for r in runs if r["cell"] == OFF})
    cells = [c for c in dict.fromkeys([*CELLS, *(r["cell"] for r in runs)]) if any(r["cell"] == c for r in runs)]
    rows = [f"seed {seeds[0]} ~ {seeds[-1]}, 도킹 {' · '.join(f'{d:g}' for d in DOCKS)} s(±{DOCK_SPREAD:.0%}), 칸 {' · '.join(cells)}", ""]
    keys = [(s, d) for d in DOCKS for s in seeds]
    full = {c: [by[c, s, d] for s, d in keys if (c, s, d) in by] for c in cells}
    rows += ["| 잰 것(판마다 평균, 합은 합) | " + " | ".join(f"{c}({len(full[c])}판)" for c in cells) + " |",
             "|" + "---|" * (len(cells) + 1)]
    means = [("주문 시간(s)", order_mean, 1), ("주문 다 끝난 때(s)", lambda r: r["orders_end"] or LIMIT_S, 1),
             ("바퀴 시간(s)", lambda r: r["lap_s"] or LIMIT_S, 1), ("덮은 비율", lambda r: r["covered"], 4),
             ("비킬 자리 찾기 수", lambda r: r["yield_calls"], 1), ("비키기(CLEAN_YIELD)", lambda r: r["codes"]["CLEAN_YIELD"], 1),
             ("집으로 감(CLEAN_HOME)", lambda r: r["codes"]["CLEAN_HOME"], 2), ("보낸 다리(CLEAN_SENT)", lambda r: r["codes"]["CLEAN_SENT"], 1)]
    for name, f, n in means:
        rows.append(f"| {name} | " + " | ".join(f"{st.mean(map(f, full[c])):.{n}f}" if full[c] else "-" for c in cells) + " |")
    sums = [("접촉(직전 멈춤 + 겹친 걸음)", SAFETY["접촉"]), ("격리", SAFETY["격리"]), ("위반", SAFETY["위반"]),
            ("CLEAN_STUCK", lambda r: r["codes"]["CLEAN_STUCK"]), ("시간 상한으로 그침", lambda r: r["budget_cut"]),
            ("보냈다 세웠다 되풀이(1 s 안)", lambda r: r["flaps"]), ("집 가다 섬", lambda r: r["home_stops"]),
            ("집 가다 선 시간(s)", lambda r: r["home_stop_s"]), ("집 가다 오래 서서 다시 감", lambda r: r["home_goes_on"]),
            ("넘긴 줄", lambda r: r["skipped"]), ("우회(CLEAN_DETOUR)", lambda r: r["codes"]["CLEAN_DETOUR"]),
            ("다시 시도(CLEAN_AVOID_RETRY)", lambda r: r["codes"]["CLEAN_AVOID_RETRY"]),
            ("주문 못 끝낸 판", lambda r: r["orders_end"] is None),
            ("바퀴 못 끝낸 판", lambda r: r["lap_s"] is None)]
    for name, f in sums:
        rows.append(f"| {name} | " + " | ".join(str(sum(map(f, full[c]))) for c in cells) + " |")
    rows.append("| 비킬 자리 찾기 가장 긴(s) | " + " | ".join(f"{max((r['yield_max_s'] for r in full[c]), default=0):.3f}" for c in cells) + " |")
    rows.append("| 한 걸음(관제 포함) 가장 긴(s) | " + " | ".join(f"{max((r['step_max_s'] for r in full[c]), default=0):.3f}" for c in cells) + " |")
    rows.append("| 최소 중심 / 몸 거리(m) | " + " | ".join(
        f"{min((r['min_centre'] for r in full[c]), default=math.nan):.3f} / "
        f"{min((r['min_body'] for r in full[c] if r['min_body'] is not None), default=math.nan):.3f}" for c in cells) + " |")
    off_kinds = kinds(full.get(OFF, []))
    for c in cells[1:]:
        pairs = [(by[c, s, d], by[OFF, s, d]) for s, d in keys if (c, s, d) in by and (OFF, s, d) in by]
        if not pairs:
            continue
        on, off = map(list, zip(*pairs, strict=True))
        checks = judge(on, off)
        new = sorted(kinds(on) - off_kinds)
        slow = st.mean(map(order_mean, on)) / st.mean(map(order_mean, off)) - 1
        rows += ["", f"**{c} 대 끔({len(pairs)}쌍)**", ""]
        if verdict:
            # README 3.3: seed 351 ~ 370 x 도킹 둘 = 40쌍, 자세 0.2 s(--pose-every 2)
            need = {(s, d) for s in range(351, 371) for d in DOCKS}
            have = {(s, d) for s, d in keys} == need and len(pairs) == len(need)
            have = have and all(r.get("pose_every") == POSE_EVERY for r in on + off)
            halt = stopped(runs, c)
            checks = [(f"판: {len(pairs)}/{len(need)}쌍(seed 351 ~ 370, 자세 0.2 s)", have), *checks] + ([(f"같은 실패 두 번({halt})으로 멈춤", False)] if halt else [])
            rows.append(f"판정: **{'통과' if all(ok for _, ok in checks) else '미달'}**")
        rows += [f"- {name}: {'통과' if ok else '미달'}" if verdict else f"- {name}" for name, ok in checks]
        rows.append(f"- 기록: 새 위반 종류 {new or '없음'}, 주문 시간 {slow:+.1%}")
        rows += [f"- 위반(seed {r['seed']}, 도킹 {r['dock_s']:g} s): {v}" for r in on for v in r["violations"]]
    rows += [f"- 끔 위반(seed {r['seed']}, 도킹 {r['dock_s']:g} s): {v}" for r in full.get(OFF, []) for v in r["violations"]]
    if not verdict:
        rows += ["", "판정에 쓰지 않는 기록이다."]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="351-370")
    ap.add_argument("--pose-every", type=int, default=POSE_EVERY)
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--docks", nargs="+", type=float, default=list(DOCKS))
    ap.add_argument("--out", default="dev")
    ap.add_argument("--report")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--set", nargs="+", default=[], metavar="KEY=VALUE",
                    help="'켤 설정' 칸(README 3.4): 켤 스위치를 모은 관제 파라미터. 주면 이 칸을 --cells에 더한다")
    args = ap.parse_args()
    if args.set:
        CELLS[SET] = {k: json.loads(v) for k, v in (x.split("=", 1) for x in args.set)}
        args.cells = [*args.cells, SET]
    name = args.report or args.out
    log = HERE / f"headless_{name}.jsonl"
    runs = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    lo, _, hi = args.seeds.partition("-")
    seeds = list(range(int(lo), int(hi or lo) + 1))
    if not args.report:
        have = {(r["cell"], r["seed"], r["dock_s"]) for r in runs}
        todo = [(c, s, d) for d in args.docks for s in seeds for c in args.cells if (c, s, d) not in have]
        with ProcessPoolExecutor(args.jobs) as pool:
            jobs = {pool.submit(run, *k, args.pose_every, CELLS[k[0]]): k for k in todo}
            for fut in as_completed(jobs):
                if fut.cancelled():
                    continue
                r = fut.result()
                runs.append(r)
                with log.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
                print(f"{r['cell']} seed {r['seed']} 도킹 {r['dock_s']:g}: 접촉 {SAFETY['접촉'](r)}, 격리 {len(r['isolated'])}, "
                      f"위반 {len(r['violations'])}, 주문 {r['shipped']}/{r['orders']} {r['orders_end']}, 바퀴 {r['lap_s']}, "
                      f"되풀이 {r['flaps']}, 비킴 찾기 {r['yield_calls']}번 최대 {r['yield_max_s']:.3f} s, 벽시계 {r['wall_s']} s", flush=True)
                halted = {c for c in CELLS if stopped(runs, c)}
                for other, k in jobs.items():
                    if k[0] in halted and not other.done():
                        other.cancel()
    text = report(runs, name == "verdict", seeds)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
