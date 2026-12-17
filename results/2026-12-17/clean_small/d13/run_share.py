"""D13 헤드리스 판: 서쪽 넓은 줄을 닦는 청소 로봇 곁을 운반 로봇이 지나는 장면에서 clean_share 끔 · 켬을 견준다.

    python3 results/2026-12-17/clean_small/d13/run_share.py --seeds 201-205 --out final
    python3 results/2026-12-17/clean_small/d13/run_share.py --scene wide4 --seeds 1-10 --out /tmp/wide4

기능이 돈 판: 같은 넓은 줄 다리 하나 안에서 아래 둘이 차례로 있었던 판(README의 정의).
  1. 청소 로봇이 줄 위를 달리고 남은 줄이 앞 띠보다 길 때, 끈 규칙의 만남 검사는 운반 로봇 R 때문에 세우는데
     켠 규칙은 세우지 않았다(제품의 _clean_meeting을 앞 띠만 끄고 같은 순간에 한 번 더 불러 본다).
  2. 그 뒤 같은 다리에서 둘 다 움직이며 R과의 중심 거리가 0.40 m 안의 극소점을 지났다.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(REPO / "tools"), str(REPO / "pc/fleet_core"), str(REPO / "sim/fake_robots")]
import clean_share_sweep as cs  # noqa: E402

CLEANER = cs.CLEANER
DEMO = {"clean_avoid": True, "clean_route_legs": True, "clean_skip_parked": True, "clean_nav2_avoid": True,
        "clean_trim_parked": True, "clean_avoid_remember": True, "clean_edge_every": 0}
CELLS = {"off": {}, "on": {"clean_share": True}}
HOME = {"pode1": "P-2", "pode2": "P-3", CLEANER: "P-1"}
# 장면: 주문 수, 주문 간격 s, 청소 바퀴 수, 닦을 청소 줄(None이면 14줄 모두). 본 판은 south3
SCENES = {
    "day": dict(count=6, gap=0.0, laps=1, lines=None),
    "flow": dict(count=12, gap=30.0, laps=2, lines=None),
    "west": dict(count=12, gap=0.0, laps=8, lines=(0, 1, 2, 3, 4)),
    "wide4": dict(count=12, gap=0.0, laps=8, lines=(0, 1, 3, 4)),
    "south": dict(count=12, gap=0.0, laps=12, lines=(0, 1)),
    "south3": dict(count=12, gap=0.0, laps=12, lines=(0, 1, 3)),
}
LIMIT_S, STALL_S = 1500.0, 90.0
ON_LINE_M = 0.03  # 청소 로봇이 그 줄 위에 있다고 보는 거리(줄로 가는 구간은 뺀다)
LAP = re.compile(r"lap (\d+) in ([\d.]+) s: .*covered ([\d.]+)")


def make_world(scene, cell, seed):
    from fake_robots.world import six_orders
    from fake_robots.world.world import ZoneWorld

    s = SCENES[scene]
    w = ZoneWorld(layout="v7", seed=seed, robots=dict(HOME), cleaners=(CLEANER,), rng_per_robot=True,
                  orders=six_orders(gap_s=s["gap"], count=s["count"]),
                  overrides={**DEMO, **CELLS[cell], "clean_max_laps": s["laps"]})
    if s["lines"] is not None:
        plan = w.traffic._clean_plan
        plan.lines = [plan.lines[k] for k in s["lines"]]
    x0, y0, x1, y1 = w.site.bounds()
    res = 0.025  # 물체 없는 비용 지도
    empty = (res, x0 - 0.05, y0 - 0.05, math.ceil((x1 - x0 + 0.1) / res), math.ceil((y1 - y0 + 0.1) / res), [])
    return w, empty


def watch(w, seen):
    """끈 규칙이면 세웠는데 켠 규칙은 세우지 않은 순간을 seen에 적는다. 제품 판단은 바꾸지 않는다."""
    from fleet_core.fleet_map.geometry import point_segment_distance
    t = w.traffic
    real, band = t._clean_meeting, t._share_band

    def meeting(m, job):
        off = (None, "")
        rest = t._clean_rest(m, job) if band(m, job) is not None else []
        left = sum(math.dist(a, b) for a, b in zip(rest, rest[1:], strict=False))
        if (left > t.params.clean_share_ahead_m
                and point_segment_distance((m.x, m.y), *job.segs[job.leg.line]) <= ON_LINE_M):
            gaps = dict(job.gaps_seen)
            t._share_band = lambda *_: None
            try:
                off = real(m, job)
            finally:
                t._share_band = band
                job.gaps_seen = gaps
        got = real(m, job)
        if got[0] is None and off[0] is not None:
            seen.append({"t": w.t, "goal": job.goal_id, "line": job.leg.line, "robot": off[0].name,
                         "why": off[1], "left_m": round(left, 3),
                         "holds": sorted(t.grants.nodes_of(m.name))})
        return got

    t._clean_meeting = meeting


def passes(seen, track, dt):
    """지나감 사건. track: 로봇마다 걸음별 (x, y), goals: 걸음별 청소 goal 번호(넓은 줄 다리일 때만)."""
    ts, goals, xy = track["t"], track["goal"], track["xy"]
    out = []
    vc = cs.speeds(xy[CLEANER], dt)
    first = {}
    for s in seen:
        first.setdefault((s["goal"], s["robot"]), s)
    for (goal, name), s in first.items():
        d = [math.dist(a, b) for a, b in zip(xy[CLEANER], xy[name], strict=True)]
        vr = cs.speeds(xy[name], dt)
        for i in cs.local_minima(d):
            if (ts[i] >= s["t"] and goals[i] == goal and d[i] <= cs.PASS_NEAR_M
                    and vr[i] >= cs.PASS_CARRIER_MPS and vc[i] >= cs.PASS_CLEANER_MPS):
                out.append({**s, "pass_t": round(ts[i], 1), "gap_m": round(d[i], 3),
                            "cleaner_at": [round(v, 3) for v in xy[CLEANER][i]],
                            "robot_at": [round(v, 3) for v in xy[name][i]]})
                break
    return out


def run(task):
    scene, cell, seed = task
    w, empty = make_world(scene, cell, seed)
    t, laps = w.traffic, SCENES[scene]["laps"]
    job = t._cleaners[CLEANER]
    carriers = [n for n in w.robots if n != CLEANER]
    seen = []
    watch(w, seen)
    track = {"t": [], "goal": [], "xy": {n: [] for n in w.robots}}
    orders_end, last, n_laps, stalled, feed = None, 0.0, 0, None, 0.0
    min_centre, min_body, touch = math.inf, math.inf, 0
    while w.t < LIMIT_S:
        if w.t >= feed:
            w.manager.on_costmap(CLEANER, *empty)
            feed = w.t + 1.0
        n = len(w.events)
        w.step()
        new = w.events[n:]
        n_laps += sum(e.code == "CLEAN_LAP_DONE" for _, e in new)
        if new:
            last = w.t
        elif w.t - last > STALL_S and not (w.orders_done() and n_laps >= laps):
            stalled = last
            break
        wide = job.goal_id is not None and t._share_leg(job.leg)
        track["t"].append(w.t)
        track["goal"].append(job.goal_id if wide else None)
        for name, r in w.robots.items():
            track["xy"][name].append((r.x, r.y))
        c = w.robots[CLEANER]
        for name in carriers:
            r = w.robots[name]
            min_centre = min(min_centre, math.dist((c.x, c.y), (r.x, r.y)))
            gap = cs.body_gap((c.x, c.y, c.yaw), (r.x, r.y, r.yaw))
            min_body, touch = min(min_body, gap), touch + (gap <= 0)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if orders_end is not None and n_laps >= laps:
            break
    codes = Counter(e.code for _, e in w.events if e.robot == CLEANER)
    done = [LAP.match(e.detail) for _, e in w.events if e.robot == CLEANER and e.code == "CLEAN_LAP_DONE"]
    lap_s = [float(m[2]) for m in done if m]
    if len(lap_s) < laps:  # 못 끝낸 바퀴는 판이 끝난 때까지 걸린 것으로 넣는다
        lap_s.append(round(w.t - job.lap_since, 1))
    return {"scene": scene, "cell": cell, "seed": seed, "t_end": w.t, "stalled_at": stalled,
            "orders": f"{w.central.finished}/{w.central.total}", "orders_end": orders_end,
            "laps_done": n_laps, "laps": laps, "lap_s": lap_s, "covered": [float(m[3]) for m in done if m],
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "violation_codes": sorted({v.code for v in w.violations}),
            "touch_ticks": touch, "min_centre": round(min_centre, 4), "min_body": round(min_body, 4),
            "guard_stops": w.guard_stops, "off_blocks": len(seen), "passes": passes(seen, track, w.dt),
            "codes": {k: codes[k] for k in ("CLEAN_STUCK", "CLEAN_YIELD", "CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED",
                                            "CLEAN_LINE_SKIPPED", "CLEAN_HOME")},
            "fingerprint": cs.fingerprint([(t_, e.robot, e.code, e.detail) for t_, e in w.events], w.t),
            "events": [[round(t_, 1), e.robot, e.code, e.detail] for t_, e in w.events]}


def judge(runs):
    by = {(r["cell"], r["seed"]): r for r in runs}
    on, off = ([r for r in runs if r["cell"] == c] for c in ("on", "off"))

    def mean(rs):
        v = [x for r in rs for x in r["lap_s"]]
        return sum(v) / len(v)
    new = {r["seed"]: sorted(set(r["violation_codes"]) - set(by["off", r["seed"]]["violation_codes"])) for r in on}
    new = {k: v for k, v in new.items() if v}
    feature, ratio = sum(bool(r["passes"]) for r in on), mean(on) / mean(off) - 1
    touch = sum(r["touch_ticks"] for r in on)
    return [("1 기능이 돈 판 >= 1", f"{sum(bool(r['passes']) for r in off)} -> {feature}", feature >= 1),
            ("2 바퀴 시간 평균 +20 % 안", f"{mean(off):.1f} s -> {mean(on):.1f} s ({ratio:+.1%})", ratio <= 0.20),
            ("3 새 위반 종류 0, 접촉 0", f"새 종류 {new or 0}, 접촉 걸음 {touch}", not new and not touch)]


def report(runs):
    rows = ["| seed | 칸 | 기능 사건 | 바퀴 s | 덮음 | 위반 | 접촉 걸음 | 최소 중심 m | 최소 몸 틈 m | guard | 주문 | 주문 끝 s "
            "| STUCK | YIELD | 줄 기다림 | 막힘 |", "|" + "---|" * 16]
    for r in sorted(runs, key=lambda r: (r["seed"], r["cell"] == "on")):
        c = r["codes"]
        end = "-" if r["orders_end"] is None else f"{r['orders_end']:.1f}"
        rows.append(f"| {r['seed']} | {'켬' if r['cell'] == 'on' else '끔'} | {len(r['passes'])} "
                    f"| {' / '.join(f'{x:.1f}' for x in r['lap_s'])} | {' / '.join(f'{x:.3f}' for x in r['covered'])} "
                    f"| {len(r['violations'])} {','.join(r['violation_codes'])} | {r['touch_ticks']} | {r['min_centre']:.3f} "
                    f"| {r['min_body']:.3f} | {r['guard_stops']} | {r['orders']} | {end} | {c['CLEAN_STUCK']} "
                    f"| {c['CLEAN_YIELD']} | {c['CLEAN_LINE_WAIT']} | {r['stalled_at'] or '-'} |")
    rows.append("")
    for r in runs:
        rows += [f"- seed {r['seed']} 줄 {p['line']}: {p['t']:.1f} s에 끈 규칙이면 섬({p['why']}), 남은 줄 {p['left_m']} m, "
                 f"쥔 지점 {p['holds']}. {p['pass_t']} s에 {p['robot']} {p['robot_at']}이 청소 {p['cleaner_at']} 곁 "
                 f"{p['gap_m']} m를 지남" for p in r["passes"]]
    if {r["cell"] for r in runs} == {"on", "off"}:
        rows += ["", "| 기준 | 끔 -> 켬 | 판정 |", "|---|---|---|"]
        rows += [f"| {a} | {b} | {'합격' if ok else '불합격'} |" for a, b, ok in judge(runs)]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="south3", choices=list(SCENES))
    ap.add_argument("--seeds", default="201-205")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True, help="확장자 없는 출력 이름(이 폴더 아래 또는 절대 경로)")
    args = ap.parse_args()
    a, _, b = args.seeds.partition("-")
    tasks = [(args.scene, c, s) for s in range(int(a), int(b or a) + 1) for c in CELLS]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        runs = list(pool.map(run, tasks))
    out = Path(__file__).parent / args.out
    out.with_suffix(".json").write_text(json.dumps(runs, ensure_ascii=False), encoding="utf-8")
    text = report(runs)
    out.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
