"""교통 제어 효과 측정: 같은 판을 잠금 켬(A) · 끔(B)으로 머리 없이 돌린다. 정의는 CRITERIA.md(판 전 고정).

    python run_baseline.py --arm locks -c default no_cleaner d2_default d2_no_cleaner --seeds 1-20 \
        --jobs 4 --out runs/runs_locks.json
    python run_baseline.py --arm nolocks --set zone_locks=false ... --out runs/runs_nolocks.json

판 하나는 tools/cleaner_defer_sweep.py의 조건으로 ZoneWorld를 만들고(eta_plan_wait/run_compare.py와 같다),
주문이 모두 끝나거나, 90 s 동안 관제 사건이 없거나(멈춤), 900 s가 되면 끝낸다. 판의 진행은 읽기만 한다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for sub in ("pc/fleet_core", "sim/fake_robots", "tools"):
    sys.path.insert(0, str(REPO / sub))

SAMPLE_S = 0.5
STILL_M, STILL_RAD = 0.002, 0.002  # 섬 걸음
ENC_IN_M, ENC_OUT_M = 0.30, 0.35  # 마주침 들어감 · 끝남
DL_NEAR_M, DL_T_S, DL_MOVE_M = 0.45, 20.0, 0.05  # 교착
TRAVEL = {"transport": ("TO_WORK", "TO_OUTBOUND", "TO_PARK"), "cleaner": ("CLEANING",)}
FAIL_CODES = ("ROBOT_ISOLATED", "GOAL_FAILED", "DOCK_FAILED", "RETREAT_FAILED", "ROBOT_TIMEOUT",
              "DEADLOCK_SEEN", "SILENT_STALL", "ROBOT_IDLE")
EXAMPLE_EVENTS_S = 10.0  # 일화 앞뒤로 옮길 관제 사건 범위
EXTRA = {"t3": "v7", "d2_t3": "d2"}  # CRITERIA 5절: seed 1 맛보기 뒤 더한 운반 3대 조건


class Episodes:
    """열쇠마다 조건이 참인 동안 한 일화. (열쇠, 시작, 끝) 목록."""

    def __init__(self):
        self.open, self.done = {}, []

    def update(self, t, key, on, start=None):
        if on and key not in self.open:
            self.open[key] = t if start is None else start
        elif not on and key in self.open:
            self.done.append((key, self.open.pop(key), t))

    def close(self, t):
        for key, start in list(self.open.items()):
            self.done.append((key, start, t))
        self.open.clear()


def run(task):
    name, seed, overrides = task
    import cleaner_defer_sweep as sweep
    from fake_robots.world.world import ZoneWorld
    if name in EXTRA:  # 운반 3대(청소 없음): pode3도 운반으로 P-1에서
        layout, kind, extra = EXTRA[name], sweep.NO_CLEANER, {}
        robots = {**sweep.TRANSPORTS, sweep.CLEANER: "P-1"}
    else:
        _, layout, kind, extra = next(c for c in sweep.CONDITIONS if c[0] == name)
        robots = dict(sweep.TRANSPORTS)
    cleaning = kind != sweep.NO_CLEANER
    if cleaning:
        robots[sweep.CLEANER] = "P-1"
    w = ZoneWorld(layout=layout, seed=seed, robots=robots, overrides={**extra, **overrides},
                  cleaners=(sweep.CLEANER,) if cleaning else ())
    t = w.traffic
    names = list(robots)
    role = {n: "cleaner" if cleaning and n == sweep.CLEANER else "transport" for n in names}
    transports = [n for n in names if role[n] == "transport"]
    win = round(DL_T_S / SAMPLE_S)
    hist = {n: deque(maxlen=win + 1) for n in names}  # (t, x, y, travelling)
    prev = {n: (w.robots[n].x, w.robots[n].y, w.robots[n].yaw) for n in names}
    wait_s, travel_s = Counter(), Counter()
    enc, enc_open = Episodes(), set()
    pair_dl, all_dl = Episodes(), Episodes()
    min_tt = math.inf
    order_done, n_reports = {}, 0
    last, last_event, stalled, orders_end = -1e9, 0.0, None, None
    phases_seen = Counter()

    def travelling(n):
        r = w.robots[n]
        return t._robots[n].phase in TRAVEL[role[n]] and not r.docked_at

    while w.t < sweep.LIMIT_S:
        n_events = len(w.events)
        w.step()
        now = w.t
        for n in names:
            r = w.robots[n]
            moving = travelling(n)
            px, py, pyaw = prev[n]
            still = (math.hypot(r.x - px, r.y - py) < STILL_M
                     and abs(math.remainder(r.yaw - pyaw, math.tau)) < STILL_RAD)
            if role[n] == "transport" and moving:
                travel_s[n] += w.dt
                if still:
                    wait_s[n] += w.dt
            prev[n] = (r.x, r.y, r.yaw)
        for a, b in combinations(names, 2):  # 가장 가까운 거리만 매 걸음(판정 아님)
            if role[a] == role[b] == "transport":
                min_tt = min(min_tt, math.dist(w.robots[a].pose, w.robots[b].pose))
        reports = w.central.reports
        while n_reports < len(reports):
            order_done[reports[n_reports].order_id] = (now, reports[n_reports].status)
            n_reports += 1
        if len(w.events) > n_events:
            last_event = now
        elif now - last_event > sweep.STALL_S:
            stalled = last_event
            break
        if now - last >= SAMPLE_S - 1e-9:
            last = now
            stuck = {}
            for n in names:
                r = w.robots[n]
                moving = travelling(n)
                phases_seen[t._robots[n].phase] += 1
                h = hist[n]
                h.append((now, r.x, r.y, moving))
                stuck[n] = (len(h) == win + 1 and all(s[3] for s in h)
                            and math.dist((h[0][1], h[0][2]), (r.x, r.y)) < DL_MOVE_M)
            for a, b in combinations(names, 2):  # 마주침: CRITERIA 2절대로 0.5 s 표본에서
                gap = math.dist(w.robots[a].pose, w.robots[b].pose)
                key = (a, b)
                if key not in enc_open and gap < ENC_IN_M:
                    enc_open.add(key)
                    enc.update(now, key, True)
                elif key in enc_open and gap > ENC_OUT_M:
                    enc_open.discard(key)
                    enc.update(now, key, False)
            for a, b in combinations(names, 2):
                on = (stuck[a] and stuck[b]
                      and math.dist(w.robots[a].pose, w.robots[b].pose) < DL_NEAR_M)
                pair_dl.update(now, (a, b), on, start=now - DL_T_S)
            movers = [n for n in names if travelling(n)]
            all_dl.update(now, "all", len(movers) >= 2 and all(stuck[n] for n in movers),
                          start=now - DL_T_S)
        if w.orders_done():
            orders_end = now
            break
    for ep in (enc, pair_dl, all_dl):
        ep.close(w.t)
    codes = Counter(e.code for _, e in w.events)

    def around(robots_, t0, t1):
        return [(round(when, 1), e.robot, e.code, e.detail) for when, e in w.events
                if t0 - EXAMPLE_EVENTS_S <= when <= t1 + EXAMPLE_EVENTS_S
                and (e.robot in robots_ or not e.robot)][:60]

    def kind_of(key):
        a, b = key
        return "tt" if role[a] == role[b] == "transport" else "tc"

    dl_examples = [{"pair": list(k) if k != "all" else k, "start": round(s, 1), "end": round(e, 1),
                    "events": around(list(k) if k != "all" else names, s, e)}
                   for k, s, e in (pair_dl.done + all_dl.done)[:3]]
    tt = [(k, s, e) for k, s, e in enc.done if kind_of(k) == "tt"]
    enc_examples = [{"pair": list(k), "start": round(s, 1), "end": round(e, 1),
                     "events": around(list(k), s, e)} for k, s, e in tt[:2]]
    return {
        "condition": name, "seed": seed, "overrides": overrides, "t_end": round(w.t, 2),
        "orders_end": orders_end, "stalled_at": stalled,
        "wait_s": round(sum(wait_s[n] for n in transports), 2),
        "travel_s": round(sum(travel_s[n] for n in transports), 2),
        "enc_tt": sum(1 for k, _, _ in enc.done if kind_of(k) == "tt"),
        "enc_tc": sum(1 for k, _, _ in enc.done if kind_of(k) == "tc"),
        "enc_tt_s": round(sum(e - s for k, s, e in enc.done if kind_of(k) == "tt"), 1),
        "min_tt_m": round(min_tt, 3),
        "dl_pair": len(pair_dl.done), "dl_pair_s": round(sum(e - s for _, s, e in pair_dl.done), 1),
        "dl_all": len(all_dl.done), "dl_all_s": round(sum(e - s for _, s, e in all_dl.done), 1),
        "dl_list": [[k if k == "all" else list(k), round(s, 1), round(e, 1)]
                    for k, s, e in pair_dl.done + all_dl.done],
        "orders": {o: [round(x, 1), st] for o, (x, st) in order_done.items()},
        "not_shipped": sum(1 for _, st in order_done.values() if st != "SHIPPED"),
        "fails": {c: codes[c] for c in FAIL_CODES if codes[c]},
        "guard_stops": w.guard_stops, "violations": len(w.violations),
        "blocked_events": codes["BLOCKED"] + codes["BLOCK_CONFIRMED"],
        "zone_waits": codes["ZONE_WAIT"], "near_yields": codes["LOCAL_YIELD"] + codes["HALL_YIELD"],
        "phases": dict(phases_seen),
        "dl_examples": dl_examples, "enc_examples": enc_examples,
    }


def seeds(text):
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True)
    ap.add_argument("-c", "--conditions", nargs="+", required=True)
    ap.add_argument("--seeds", required=True)
    ap.add_argument("--set", action="append", default=[], dest="sets", metavar="KEY=VALUE")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    import yaml
    more = {k: yaml.safe_load(v) for k, v in (p.split("=", 1) for p in args.sets)}
    tasks = [(c, s, more) for c in args.conditions for s in seeds(args.seeds)]
    out = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for got in pool.map(run, tasks):
            print(args.arm, got["condition"], got["seed"], got["orders_end"], got["stalled_at"],
                  got["dl_pair"], got["dl_all"], got["enc_tt"], flush=True)
            out.append(got)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"arm": args.arm, "overrides": more, "runs": out},
                                   ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
