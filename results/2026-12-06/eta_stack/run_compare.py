"""ETA 쌓기(출발 보정 · work_early) 헤드리스 비교. 12-05 eta_plan_wait/run_compare.py를 복사해 WORK_EARLY 수를 더함.

    python3 run_compare.py --root ROOT --arm NAME [--set KEY=VALUE ...] --seeds 1-20 \
        -c default no_cleaner d2_default d2_no_cleaner --jobs 3 --out runs_NAME.json

ROOT는 pc/fleet_core · sim/fake_robots · tools가 있는 코드 뿌리다(main 비교는 main 작업 폴더).
판 하나는 tools/cleaner_defer_sweep.py의 조건(지도, 청소 로봇 유무, 덮어쓰기)으로 ZoneWorld를 만들고,
운반 주문이 모두 끝나거나, 90 s 동안 관제 사건이 없거나(멈춤), 900 s가 되면 끝낸다(headless_eta.py와 같다).
0.5 s마다 운반 로봇의 지금 조각에 대해 관제 ETA(_eta_left_s, main은 _left_s, 조각 끝까지)와, 있으면 leg_left 거리를 읽는다.
읽기만 하므로 판의 진행은 바뀌지 않는다(main 대 이 브랜치 끔의 사건 해시로 확인한다).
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
sys.path.insert(0, str(HERE.parents[1] / "2026-12-02" / "eta_from_plan"))
from eta_err import Track  # noqa: E402

EVERY_S = 0.5
SEG_DONE = re.compile(r"^(\S+) seq (\d+) \((\w+)\) to (\S+)")
WAITED = re.compile(r"after ([\d.]+) s$")
LONGER_M = 0.1  # 12-02 표와 같은 나눔: 경로가 곧은 선보다 이만큼 넘게 긴 표본
FAIL_CODES = ("ROBOT_ISOLATED", "GOAL_FAILED", "DOCK_FAILED", "RETREAT_FAILED", "ROBOT_TIMEOUT",
              "DEADLOCK_SEEN", "SILENT_STALL", "ROBOT_IDLE")
ROOT = None


def end_kind(detail: str) -> str:
    """QUEUE_SPOT_WAIT_END 까닭: 비어서(free) · 상한(limit) · 도크(dock) · 그 밖(other)."""
    if " is free after " in detail and "dock" not in detail:
        return "free"
    if " is still held by " in detail:
        return "limit"
    if " dock is free after " in detail:
        return "dock"
    return "other"


def count_waits(events):
    """(robot, code, detail)을 시각 차례로 받아 (기다린 s 목록, 끝 까닭 수, 그 밖 까닭 수).
    로봇마다 짝짓는다: 시작 → 다음 시작 전 끝 하나. 짝 없는 끝은 twice(한 기다림의 두 번째 끝),
    끝 없이 다음 시작이 오거나 판이 끝나면 no_end."""
    waits, kinds, other, open_wait = [], Counter(), Counter(), set()
    for robot, code, detail in events:
        if code == "QUEUE_SPOT_WAIT":
            if robot in open_wait:
                kinds["no_end"] += 1
            open_wait.add(robot)
        elif code == "QUEUE_SPOT_WAIT_END":
            if robot not in open_wait:
                kinds["twice"] += 1
                continue
            open_wait.discard(robot)
            got = WAITED.search(detail)
            waits.append(float(got[1]) if got else math.nan)
            kinds[end_kind(detail)] += 1
            if end_kind(detail) == "other":
                other[detail.split(" after ")[0]] += 1
    kinds["no_end"] += len(open_wait)
    return waits, +kinds, other


def setup(root):
    global ROOT
    ROOT = Path(root)
    for sub in ("pc/fleet_core", "sim/fake_robots", "tools"):
        sys.path.insert(0, str(ROOT / sub))


def hist_add(h, key, value, step):
    h.setdefault(key, Counter())[round(value / step) * step] += 1


def current_cut(m):
    route, mo, goal = m.route, m.move_order, m.goal
    if (route is None or mo is None or goal is None or goal.mode != "order"
            or route.done >= len(route.edges)):
        return None
    return next((c for c in mo.cuts[:mo.given] if c[1] <= route.done < c[2]), None)


def run(task):
    name, seed, overrides = task
    import cleaner_defer_sweep as sweep
    from fake_robots.world.world import ZoneWorld
    _, layout, kind, extra = next(c for c in sweep.CONDITIONS if c[0] == name)
    robots = dict(sweep.TRANSPORTS)
    if kind != sweep.NO_CLEANER:
        robots[sweep.CLEANER] = "P-1"
    w = ZoneWorld(layout=layout, seed=seed, robots=robots, overrides={**extra, **overrides},
                  cleaners=() if kind == sweep.NO_CLEANER else (sweep.CLEANER,))
    t = w.traffic
    has_leg = hasattr(t, "leg_left")
    # 관제가 판단에 쓰는 ETA: 이 브랜치는 _eta_left_s(끄면 _left_s와 같다), main은 _left_s
    eta_of = getattr(t, "_eta_left_s", t._left_s)
    poses = {n: [] for n in sweep.TRANSPORTS}
    samples, last, last_event, stalled, orders_end = [], -1e9, 0.0, None, None
    while w.t < sweep.LIMIT_S:
        n_events = len(w.events)
        w.step()
        for n in poses:
            r = w.robots[n]
            poses[n].append((w.t, r.x, r.y))
        if len(w.events) > n_events:
            last_event = w.t
        elif w.t - last_event > sweep.STALL_S:
            stalled = last_event
            break
        if w.t - last >= EVERY_S - 1e-9:
            last = w.t
            legs = {leg.robot: leg for leg in t.leg_left()} if has_leg else {}
            for n in sweep.TRANSPORTS:
                m = t._robots[n]
                cut = current_cut(m)
                if cut is None:
                    continue
                leg = legs.get(n)
                samples.append({"robot": n, "order_id": m.move_order.id, "seq": cut[0],
                                "mode": m.route.edges[m.route.done].mode, "t": w.t,
                                "eta_s": eta_of(m, m.route, cut[2]),
                                "leg": None if leg is None else (
                                    leg.source, leg.straight_m, leg.left_m, leg.done_m)})
        if w.orders_done():
            orders_end = w.t
            break
    ends = {}
    digest = hashlib.sha1()
    codes = Counter()
    for when, e in w.events:
        digest.update(f"{when:.3f}|{e.robot}|{e.code}|{e.detail}\n".encode())
        codes[e.code] += 1
        hit = SEG_DONE.match(e.detail) if e.code == "SEGMENT_DONE" else None
        if hit:
            ends.setdefault((hit[1], int(hit[2])), when)
    waits, wait_ends, wait_other = count_waits((e.robot, e.code, e.detail) for _, e in w.events)
    tracks = {n: Track(v) for n, v in poses.items()}
    hist = {}
    for s in samples:
        t1 = ends.get((s["order_id"], s["seq"]))
        tr = tracks[s["robot"]]
        if t1 is None or t1 < s["t"] or not tr.covers(s["t"], t1):
            continue
        actual_s, driven = t1 - s["t"], tr.driven(s["t"], t1)
        nav = s["mode"] == "nav_goal"
        group = "nav" if nav else "fixed"
        hist_add(hist, f"time_{group}", s["eta_s"] - actual_s, 0.05)
        if s["leg"] is not None:
            source, straight, used, done = s["leg"]
            longer = source == "path" and used > straight + LONGER_M
            if longer:
                hist_add(hist, "time_nav_longer", s["eta_s"] - actual_s, 0.05)
            for key, value in (("straight", straight), ("used", used), ("done", done)):
                hist_add(hist, f"dist_{group}_{key}", value - driven, 0.002)
                if longer:
                    hist_add(hist, f"dist_longer_{key}", value - driven, 0.002)
            if nav and source == "path":
                hist_add(hist, "dist_navpath_used", used - driven, 0.002)
                hist_add(hist, "dist_navpath_straight", straight - driven, 0.002)
    return {"condition": name, "seed": seed, "overrides": overrides, "t_end": round(w.t, 2),
            "orders_end": orders_end, "stalled_at": stalled, "events_sha1": digest.hexdigest(),
            "n_events": len(w.events), "violations": len(w.violations),
            "guard_stops": w.guard_stops,
            "fails": {c: codes[c] for c in FAIL_CODES if codes[c]},
            "spot_waits": sum(codes[c] for c in ("QUEUE_SPOT_WAIT",)),
            "work_early": codes["WORK_EARLY"],
            "spot_waited_s": [round(x, 1) for x in waits],
            "spot_wait_ends": dict(wait_ends), "spot_wait_other": dict(wait_other),
            "hist": {k: {f"{v:.3f}": n for v, n in sorted(c.items())} for k, c in hist.items()}}


def seeds(text):
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--arm", required=True)
    ap.add_argument("-c", "--conditions", nargs="+", required=True)
    ap.add_argument("--seeds", required=True)
    ap.add_argument("--set", action="append", default=[], dest="sets", metavar="KEY=VALUE")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    import yaml
    more = {k: yaml.safe_load(v) for k, v in (p.split("=", 1) for p in args.sets)}
    tasks = [(c, s, more) for c in args.conditions for s in seeds(args.seeds)]
    with ProcessPoolExecutor(args.jobs, initializer=setup, initargs=(args.root,)) as pool:
        out = []
        for got in pool.map(run, tasks):
            print(args.arm, got["condition"], got["seed"], got["orders_end"], got["stalled_at"],
                  got["spot_waits"], got["work_early"], flush=True)
            out.append(got)
    args.out.write_text(json.dumps({"arm": args.arm, "root": args.root, "overrides": more,
                                    "runs": out}, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
