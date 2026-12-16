"""clean_avoid_remember 헤드리스 판: 세 바퀴를 돌려 끔 · 켬을 같은 seed로 비교한다.

    python3 results/2026-12-16/clean_avoid_remember/run_remember.py --out round1          # 기준의 판 전부(멈춤 규칙 포함)
    python3 results/2026-12-16/clean_avoid_remember/run_remember.py --scenes S1 --seeds 1-2 --out /tmp/dev

장면 · 배치 · 비용 지도는 ../clean_nav2_avoid/run_scenes.py 그대로다. 세는 법은 README의 "판 전 기준"에 있다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "clean_nav2_avoid"))
import run_scenes as rs  # noqa: E402

LAPS, LIMIT_S = 3, 2700.0
OFF = {**rs.CELLS["on"][1], "clean_trim_parked": True, "clean_max_laps": LAPS}
CELLS = {"off": OFF, "on": {**OFF, "clean_avoid_remember": True}}
NEAR_M, OVERLAP_M = 0.11, 0.025
HIT = re.compile(r"lethal ahead at \(([-\d.]+), ([-\d.]+)\)")
CODES = ("CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_AVOID_REMEMBER",
         "CLEAN_SKIPPED", "CLEAN_LINE_SKIPPED", "CLEAN_DETOUR_FAILED", "CLEAN_STUCK", "CLEAN_HOME")


def seg_of(detail):
    p = [float(v) for v in rs.GAP.match(detail).groups()[1:]]
    return (tuple(p[:2]), tuple(p[2:]))


def seg_gap(q, seg):
    (ax, ay), (bx, by) = seg
    dx, dy = bx - ax, by - ay
    d2 = dx * dx + dy * dy
    t = 0.0 if d2 <= 1e-12 else min(max(((q[0] - ax) * dx + (q[1] - ay) * dy) / d2, 0.0), 1.0)
    return math.dist(q, (ax + t * dx, ay + t * dy))


def overlap(a, b):
    """같은 줄 위 두 구간이 겹치는 길이(줄은 모두 x축과 나란하다)."""
    lo, hi = (sorted((a[0][0], a[1][0])), sorted((b[0][0], b[1][0])))
    return min(lo[1], hi[1]) - max(lo[0], hi[0])


def plan_line(traffic, seg):
    """구간이 놓인 계획 줄 번호(사건 글의 1 mm 반올림을 받아 준다)."""
    for k, (a, b) in enumerate(traffic._clean_plan.lines):
        x0, x1 = sorted((a[0], b[0]))
        if all(abs(q[1] - a[1]) <= 0.002 and x0 - 0.002 <= q[0] <= x1 + 0.002 for q in seg):
            return k
    return None


def object_only(w, target):
    """가짜 Nav2 계획기가 다른 로봇 없이 물체만 있을 때 청소 로봇 자리에서 target까지 길을 찾는가."""
    from fake_robots.world.nav_goal import plan_around
    r = w.robots[rs.sweep.CLEANER]
    return plan_around(w.space, w.radius, r.pose, target, w.schedule.objects_now(w.t)) is not None


def outcome(retry, skipped):
    """다시 보낸 구간이 어떻게 끝났나: cleaned, transport, object(다른 까닭은 모두 여기)."""
    ends = [x for x in skipped if x["lap"] == retry["lap"] and x["t"] >= retry["t"] and x["line"] == retry["line"]
            and overlap(x["seg"], retry["seg"]) > OVERLAP_M]
    if not ends:
        return "cleaned"
    by_robot = all(re.search(r"pode\d", x["why"]) or x["joint"] for x in ends)
    return "transport" if by_robot else "object"


def run(task):
    scene, cell, seed = task
    from fleet_core.coverage import covered_by
    at, box = rs.SCENES[scene], []
    robots = {**rs.sweep.TRANSPORTS, rs.sweep.CLEANER: "P-1"}
    w = rs.world_class(at, box)(layout="v7", seed=seed, robots=robots, overrides=dict(CELLS[cell]),
                                cleaners=(rs.sweep.CLEANER,), rng_per_robot=True)
    t, job = w.traffic, w.traffic._cleaners[rs.sweep.CLEANER]
    got = t._robots[rs.sweep.CLEANER]
    orders_end, ended, stalled, last = None, False, None, 0.0
    trails, trail, trail_lap, laps, kept = {n: [] for n in range(1, LAPS + 1)}, [], 1, {}, {}
    near = dict.fromkeys(robots, math.inf)
    mine, bad_stops, bad_retries, stops = [], [], [], Counter()
    retries, skipped, tries, joint = [], [], [], None
    seen = 0
    while w.t < LIMIT_S and not (ended and orders_end is not None):
        target = job.leg.points[-1] if job.leg else None
        lap, seg = job.lap, job.segs[job.leg.line] if job.leg and job.leg.kind == "line" else None
        w.step()
        new, seen = w.events[seen:], len(w.events)
        if new:
            last = w.t
        elif w.t - last > rs.sweep.STALL_S:
            stalled = last
            break
        if orders_end is None and w.orders_done():
            orders_end = w.t
        for when, e in new:
            if e.robot != rs.sweep.CLEANER:
                continue
            mine.append((round(when, 2), e.code, e.detail))
            if e.code == "CLEAN_LAP_START":
                lap = int(re.match(r"lap (\d+)", e.detail)[1])
            elif e.code == "CLEAN_LAP_DONE":
                hit = re.match(r"lap (\d+) in ([\d.]+) s", e.detail)
                laps[int(hit[1])] = float(hit[2])
                ended = int(hit[1]) >= LAPS
            elif e.code == "CLEAN_AVOID_STOP":
                stops[lap] += 1
                q = tuple(float(v) for v in HIT.search(e.detail).groups())
                k = None
                # 보내기 전에 막힌 줄은 다리가 없다: 사건의 줄 번호로 찾는다
                if e.detail.startswith("line"):
                    k = plan_line(t, seg if seg is not None and "not sent" not in e.detail
                                  else job.segs[int(e.detail.split()[1][:-1])])
                if lap >= 2 and any(seg_gap(q, g) <= NEAR_M for g in kept.get(k, ())):
                    bad_stops.append((round(when, 2), lap, k, e.detail))
            elif e.code == "CLEAN_AVOID_RETRY":
                again = seg_of(e.detail)
                k = plan_line(t, again)
                if lap >= 2 and any(overlap(again, g) > OVERLAP_M for g in kept.get(k, ())):
                    bad_retries.append((round(when, 2), lap, k, e.detail))
                retries.append({"t": when, "lap": lap, "line": k, "seg": again})
            elif e.code == "CLEAN_DETOUR_FAILED":
                joint = (when, object_only(w, target))
            elif e.code == "CLEAN_SKIPPED":
                again = seg_of(e.detail)
                skipped.append({"t": when, "lap": lap, "line": plan_line(t, again), "seg": again,
                                "why": e.detail.split("): ", 1)[1],
                                "joint": joint is not None and joint[0] == when and joint[1]})
            elif e.code == "CLEAN_AVOID_REMEMBER" and "remembers it" in e.detail:
                again = seg_of(e.detail)
                k = plan_line(t, again)
                old = kept.setdefault(k, [])
                # 앞서 기억한 구간과 합쳐진 것도 센다: 이미 기억으로 이어진 다시 보냄(used)은 다시 세지 않는다
                mine_now = [x for x in retries if x["line"] == k and not x.get("used")
                            and overlap(x["seg"], again) > OVERLAP_M]
                ends = [outcome(x, skipped) for x in mine_now]
                for x in mine_now:
                    x["used"] = True
                # 마지막 것이 기억하게 한 다시 보냄이다. 앞선 것은 닦였거나 운반 로봇 때문이면 뺀다
                tries.append({"line": k, "seg": again, "lap": lap, "before": ends[:-1],
                              "count": len(ends) - sum(x != "object" for x in ends[:-1])})
                old.append(again)
        if at is not None:
            for n, r in w.robots.items():
                if not r.removed:
                    near[n] = min(near[n], math.dist((r.x, r.y), at))
        if trail and job.lap != trail_lap:  # 집에 가지 않고 이어지는 바퀴에서도 자취를 나눈다
            trails[trail_lap].append(trail)
            trail = []
        if job.goal_id is not None and job.leg is not None and job.leg.kind in ("line", "detour"):
            if not trail or math.dist(trail[-1], (got.x, got.y)) >= rs.sweep.TRAIL_STEP_M:
                trail.append((got.x, got.y))
                trail_lap = job.lap
        elif trail:
            trails[trail_lap].append(trail)
            trail = []
    if trail:
        trails[trail_lap].append(trail)
    plan, body = t._clean_plan, w.params.robot_radius_m + rs.RADIUS
    cover = []
    for n in range(1, LAPS + 1):
        hit = covered_by(plan.grid, plan.params, trails[n]) if trails[n] else None
        cover.append(0.0 if hit is None else round(float((hit & plan.free).sum() / plan.free.sum()), 4))
    codes = Counter(c for _, c, _ in mine)
    return {"scene": scene, "cell": cell, "seed": seed, "overrides": CELLS[cell], "t_end": round(w.t, 1),
            "orders_end": orders_end, "stalled_at": stalled, "laps": laps, "covered": cover,
            "violations": [f"{v.code} {v.robot} {v.t:.1f}" for v in w.violations],
            "object_gap": {n: d - body for n, d in near.items()} if at else {},
            "bad_stops": bad_stops, "bad_retries": bad_retries, "stops": dict(stops), "tries": tries,
            "remembered": sum("remembers it" in d for _, c, d in mine if c == "CLEAN_AVOID_REMEMBER"),
            "skips": sum("skips the remembered" in d for _, c, d in mine if c == "CLEAN_AVOID_REMEMBER"),
            "codes": {c: codes[c] for c in CODES}, "events": mine,
            "digest": hashlib.sha1(repr([(round(s, 2), e.robot, e.code, e.detail) for s, e in w.events])
                                   .encode()).hexdigest()[:12]}


def touched(r):
    return [n for n, d in r["object_gap"].items() if d < 0.0]


def bad_tries(r):
    return [x for x in r["tries"] if x["count"] != 1]


def report(runs):
    by = {(r["scene"], r["cell"], r["seed"]): r for r in runs}
    rows = ["| 장면 | 칸 | 판(세 바퀴 끝냄) | 기억한 구간 앞 멈춤 | 기억한 구간 다시 보냄 | 기억 전 다시 보냄이 한 번이 아닌 구간 (뺀 횟수) | 위반 | 물체 접촉 판 | 기억/넘김 | 멈춤 1·2·3바퀴 "
            "| 덮은 비율 1·2·3바퀴 | 바퀴 시간 s 1·2·3 | STUCK |", "|" + "---|" * 13]
    for scene in dict.fromkeys(r["scene"] for r in runs):
        for cell in CELLS:
            q = [r for r in runs if (r["scene"], r["cell"]) == (scene, cell)]
            if not q:
                continue
            trio = range(1, LAPS + 1)
            rows.append(
                f"| {scene} | {'켬' if cell == 'on' else '끔'} | {len(q)} ({sum(LAPS in r['laps'] for r in q)}) "
                f"| {sum(len(r['bad_stops']) for r in q)} | {sum(len(r['bad_retries']) for r in q)} "
                f"| {sum(len(bad_tries(r)) for r in q)} ({sum(y != 'object' for r in q for x in r['tries'] for y in x['before'])}) "
                f"| {sum(len(r['violations']) for r in q)} | {sum(bool(touched(r)) for r in q)} "
                f"| {sum(r['remembered'] for r in q)}/{sum(r['skips'] for r in q)} "
                f"| {' · '.join(str(sum(r['stops'].get(n, 0) for r in q)) for n in trio)} "
                f"| {' · '.join(f'{rs.mean([r['covered'][n - 1] for r in q]):.3f}' for n in trio)} "
                f"| {' · '.join(f'{rs.mean([r['laps'].get(n) for r in q]):.0f}' for n in trio)} "
                f"| {sum(r['codes']['CLEAN_STUCK'] for r in q)} |")
    rows.append("")
    every = []
    for scene in dict.fromkeys(r["scene"] for r in runs):
        pairs = [(r, by[scene, "off", r["seed"]]) for r in runs
                 if (r["scene"], r["cell"]) == (scene, "on") and (scene, "off", r["seed"]) in by]
        d = [a["orders_end"] - b["orders_end"] for a, b in pairs if None not in (a["orders_end"], b["orders_end"])]
        every += d if scene != "S0" else []
        rows.append(f"- {scene} 켬 − 끔 주문 끝 {len(d)}/{len(pairs)}쌍 평균 {rs.mean(d):+.2f} s"
                    + (f" ({min(d):+.1f} ~ {max(d):+.1f})" if d else "")
                    + f", 사건 기록이 같은 판 {sum(a['digest'] == b['digest'] for a, b in pairs)}/{len(pairs)}")
    rows.append(f"- 물체 장면 전체 {len(every)}쌍 평균 {rs.mean(every):+.2f} s")
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", nargs="+", default=list(rs.SCENES), choices=list(rs.SCENES))
    ap.add_argument("--seeds", type=rs.span, default=rs.span("161-165"))
    ap.add_argument("--s0-seeds", type=rs.span, default=rs.span("161-162"))
    ap.add_argument("--jobs", type=int, default=9)
    ap.add_argument("--out", default="round1")
    args = ap.parse_args()
    tasks = [(s, c, k) for s in args.scenes for c in CELLS for k in (args.s0_seeds if s == "S0" else args.seeds)]
    first = [x for x in tasks if x[0] == "S1" and x[2] in args.seeds[:2]]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        runs = list(pool.map(run, first))
        # 멈춤 규칙: S1 첫 2 seed에서 2번 기준이 깨지면 나머지를 돌리지 않는다
        stop = any(r["cell"] == "on" and (r["bad_stops"] or r["bad_retries"] or bad_tries(r)) for r in runs)
        if not stop:
            runs += pool.map(run, [x for x in tasks if x not in first])
    runs.sort(key=lambda r: tasks.index((r["scene"], r["cell"], r["seed"])))
    text = report(runs) + ("\n- **멈춤 규칙에 걸려 S1 첫 2 seed에서 멈췄다**" if stop else "")
    out = HERE / args.out
    out.with_suffix(".json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
