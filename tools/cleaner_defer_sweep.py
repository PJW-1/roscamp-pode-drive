"""청소 로봇 겹침 판정 조건 x seed 판을 머리 없는 세계에서 돌려 미룸 원인 표를 찍는다.

    python3 tools/cleaner_defer_sweep.py                      # 모든 조건, seed 1~5
    python3 tools/cleaner_defer_sweep.py -c default ahead05 --seeds 1 2 --jobs 4
    python3 tools/cleaner_defer_sweep.py --json out.json --md out.md
    python3 tools/cleaner_defer_sweep.py -c default --trace --json out.json   # STUCK · 긴 대기 기록
    python3 tools/cleaner_defer_sweep.py -c default --set clean_band_from_plan=true   # 값을 바꿔서

판: 운반 pode1(P-2)·pode2(P-3) + 청소 pode3(P-1), cleaners pode3. 운반 주문이 모두 끝나고 청소
첫 바퀴가 끝나면(청소 없음 판은 주문만, 청소 혼자 판은 바퀴만) 멈춘다. 상한 900 s.
지연은 같은 배치·seed의 청소 없음 판과 비교한다.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
for sub in ("pc/fleet_core", "sim/fake_robots"):
    if str(REPO / sub) not in sys.path:
        sys.path.insert(0, str(REPO / sub))

CLEANER = "pode3"
TRANSPORTS = {"pode1": "P-2", "pode2": "P-3"}
LIMIT_S = 900.0
STALL_S = 90.0  # 이만큼 어떤 관제 사건도 없으면 서로 막힌 것으로 보고 판을 끝낸다
TRAIL_STEP_M = 0.02  # 받은 위치는 이만큼 움직일 때마다 한 점씩 이어 덮은 칸을 잰다

# ---- 조건: (이름, 배치, 판 종류, 파라미터 바꿈) ----
NO_CLEANER, ALONE, FLEET = "no_cleaner", "alone", "fleet"
AHEAD = {"clean_hold_check": "ahead", "clean_base_check": "ahead"}
R3_ONLY = {"clean_hold_check": "off", "clean_base_check": "off"}
CONDITIONS = [
    ("no_cleaner", "v7", NO_CLEANER, {}),
    ("alone", "v7", ALONE, {}),
    ("default", "v7", FLEET, {}),
    ("no_edge", "v7", FLEET, {"clean_edge_every": 0}),
    ("no_tuck", "v7", FLEET, {"clean_tuck_rows": 0}),
    ("reach015", "v7", FLEET, {"clean_conflict_reach_m": 0.15}),
    ("r2_off", "v7", FLEET, {"clean_hold_check": "off"}),
    ("r4_off", "v7", FLEET, {"clean_base_check": "off"}),
    ("ahead05", "v7", FLEET, {**AHEAD, "clean_conflict_ahead_m": 0.5}),
    ("ahead10", "v7", FLEET, {**AHEAD, "clean_conflict_ahead_m": 1.0}),
    ("r3_only", "v7", FLEET, R3_ONLY),
    ("reach015_ahead05", "v7", FLEET,
     {**AHEAD, "clean_conflict_ahead_m": 0.5, "clean_conflict_reach_m": 0.15}),
    ("reach015_r3_only", "v7", FLEET, {**R3_ONLY, "clean_conflict_reach_m": 0.15}),
    ("d2_no_cleaner", "d2", NO_CLEANER, {}),
    ("d2_alone", "d2", ALONE, {}),
    ("d2_default", "d2", FLEET, {}),
    ("d2_no_edge", "d2", FLEET, {"clean_edge_every": 0}),
    ("d2_no_tuck", "d2", FLEET, {"clean_tuck_rows": 0}),
    ("d2_reach015", "d2", FLEET, {"clean_conflict_reach_m": 0.15}),
    ("d2_r3_only", "d2", FLEET, R3_ONLY),
]
NAMES = [c[0] for c in CONDITIONS]

# ---- 미룸 이유 문자열 → 원인 ----
CAUSES = [("R1", "not a shared zone"), ("R2", " is held by "), ("R3", " stands near"),
          ("R4", "'s base passes near"), ("take", "cannot take"),
          ("path", "the joined path is not clear"), ("blocked", "blocked for"),
          ("meet", "meets "), ("wait", " waits for ")]
CAUSE_NAMES = [c for c, _ in CAUSES] + ["other"]
TRANSPORT_BLOCK = {"BLOCKED", "BLOCKED_WAIT", "BLOCK_CONFIRMED", "ZONE_MARKED_BLOCKED"}
TRANSPORT_YIELD = {"HALL_YIELD", "LOCAL_YIELD", "ZONE_WAIT", "RETREAT_WAIT", "BASE_END_WAIT"}
# 청소 로봇 비키기(4-6)와 줄 앞 기다림 사건: 판 전체에서 센다. BACKUP은 후진으로 비킨 CLEAN_YIELD
CLEAN_YIELD_CODES = ("CLEAN_YIELD", "BACKUP", "CLEAN_HOME", "CLEAN_STUCK", "CLEAN_LINE_WAIT")
LAP = re.compile(r"lap 1 in ([\d.]+) s: (\d+)/(\d+) lines, (\d+) deferrals, skipped \[([^\]]*)\]"
                 r".*covered ([\d.]+)")


def cause(detail: str) -> str:
    why = detail.split(": ", 1)[-1]
    return next((name for name, key in CAUSES if key in why), "other")


# ---- STUCK · 긴 대기 기록 (docs/cleaner_v7_stuck_criteria_2026-12-02.md 1절) ----
WAIT_S, WAIT_MOVE_M = 5.0, 0.05  # 이 거리 안에 이 시간 넘게 머물면 긴 대기
STAND_S, STAND_MOVE_M = 1.0, 0.01  # 운반 로봇이 서 있다고 보는 기준
NEAR_ROBOT_M = 0.45  # 막힌 로봇의 원인으로 볼 가장 가까운 로봇 거리
O_IN, O_IN_NEAR_M = "O_IN", 0.30
RULES = [*CAUSES, ("leave", "does not leave")]
WHY_CODES = ("CLEAN_LINE_WAIT", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED", "CLEAN_YIELD",
             "CLEAN_HOME", "CLEAN_STUCK", "BLOCKED_WAIT")
NAMED = re.compile(r"pode\d+")
NODES = re.compile(r"\['?([^\]]*)\]|^(\S+) is held by")


def rule(why: str) -> str:
    return next((name for name, key in RULES if key in why), "none" if not why else "other")


class Trace:
    """판 하나의 STUCK과 긴 대기마다 막은 이유와 운반 로봇 상태를, 운반 로봇의 대기 초를 적는다."""

    def __init__(self, w, transports, cleaning: bool):
        self.w, self.transports, self.cleaning = w, transports, cleaning
        self.records, self.open, self.seen = [], None, 0
        self.last = {}
        self.anchor = None
        self.past = {n: deque(maxlen=round(STAND_S / w.dt) + 1) for n in w.robots}
        self.waits = {n: Counter() for n in transports}
        self.by_node = {n: Counter() for n in transports}
        self.by_cause = {n: Counter() for n in transports}  # "wait:지점:쥔 로봇", "blocked:영역:가까운 로봇"
        site = w.site
        self.o_in = site.node_pose(O_IN) if O_IN in site.nodes else None
        # 폭 0.2 m 넘는 것만 진열대다(주차 칸 벽은 뺀다). 진열대 A가 가장 북쪽, 나머지는 남쪽 진열대
        shelves = sorted((tuple(r) for r in site.shelves if r[2] - r[0] > 0.2), key=lambda r: r[1])
        self.a_low = shelves[-1][1] if shelves else math.inf
        self.s_low = min((r[1] for r in shelves[:-1]), default=-math.inf)
        self.s_top = max((r[3] for r in shelves[:-1]), default=-math.inf)

    def area(self, x: float, y: float) -> str:
        if x < 0.65:
            return "west"
        if self.s_top < y < self.a_low:
            return "middle"
        if x < 1.62 and y < self.s_low:
            return "south"
        return "east"

    def standing(self, name: str) -> bool:
        past, r = self.past[name], self.w.robots[name]
        return (len(past) == past.maxlen
                and math.dist(past[0], (r.x, r.y)) < STAND_MOVE_M)

    def step(self) -> None:
        w, grants = self.w, self.w.grants()
        waiting = grants.waiting()
        for n, r in w.robots.items():
            self.past[n].append((r.x, r.y))
        for n in self.transports:
            r = w.robots[n]
            if r.removed:
                continue
            near_o_in = self.o_in is not None and math.dist((r.x, r.y), self.o_in) <= O_IN_NEAR_M
            holders = {node: grants.node_holder(node) for node in waiting.get(n, ())
                       if node in w.site.nodes}
            if waiting.get(n):
                self.waits[n]["wait_s"] += w.dt
            for node, holder in holders.items():
                self.by_cause[n][f"wait:{node}:{holder or '-'}"] += w.dt
            by_cleaner = [node for node, h in holders.items() if h == CLEANER]
            if by_cleaner:
                self.waits[n]["wait_on_cleaner_s"] += w.dt
                for node in by_cleaner:
                    self.by_node[n][node] += w.dt
            h1 = any(node in (O_IN, "O_OUT") for node in by_cleaner)
            if r.run is not None and getattr(r.run, "blocked", False):
                self.waits[n]["blocked_s"] += w.dt
                gaps = {o: math.dist((r.x, r.y), (q.x, q.y)) for o, q in w.robots.items()
                        if o != n and not q.removed}
                who = min(gaps, key=gaps.get, default=None)
                near = who if who is not None and gaps[who] <= NEAR_ROBOT_M else "-"
                self.by_cause[n][f"blocked:{self.area(r.x, r.y)}:{near}"] += w.dt
                if who == CLEANER and gaps[who] <= NEAR_ROBOT_M:
                    self.waits[n]["blocked_by_cleaner_s"] += w.dt
                    self.by_node[n][f"blocked@{self.area(r.x, r.y)}"] += w.dt
                    h1 = h1 or near_o_in
            if h1:
                self.waits[n]["h1_s"] += w.dt
        if not self.cleaning:
            return
        job, c = w.traffic._cleaners[CLEANER], w.robots[CLEANER]
        for t, e in w.events[self.seen:]:
            if e.robot != CLEANER:
                continue
            if e.code in ("CLEAN_HOME", "CLEAN_YIELD"):
                self.last[e.code] = f"{t:.1f} {e.detail}"
            elif e.code == "CLEAN_STUCK":
                # 집으로 가게 된 까닭과 그 전에 비킨 자리를 같이 적는다
                self.records.append({**self.snapshot(job), "kind": "stuck", "event": e.detail,
                                     "last_home": self.last.get("CLEAN_HOME", ""),
                                     "last_yield": self.last.get("CLEAN_YIELD", "")})
        self.seen = len(w.events)
        if job.lap < 1:
            return
        if job.stage == "home" and not job.refuge:
            # 집 자리에서 바퀴 사이에 쉬는 동안은 대기가 아니다: 열린 구간을 닫고 새로 재지 않는다
            self.close()
            self.anchor = None
            return
        here = (c.x, c.y)
        if self.anchor is None or math.dist(here, self.anchor[1]) > WAIT_MOVE_M:
            self.close()
            self.anchor = (w.t, here, len(w.events))
        elif self.open is None and w.t - self.anchor[0] > WAIT_S:
            # t는 구간 시작, 나머지 칸은 WAIT_S가 지난 시각(snap_t)의 상태다
            snap = self.snapshot(job)
            self.open = {**snap, "kind": "wait", "t": round(self.anchor[0], 1), "snap_t": snap["t"]}

    def close(self) -> None:
        if self.open is None:
            return
        w, rec = self.w, self.open
        rec["dur"] = round(w.t - self.anchor[0], 1)
        said = [(e.code, e.detail) for t, e in w.events[max(self.anchor[2] - 3, 0):]
                if e.robot == CLEANER and e.code in WHY_CODES and t >= self.anchor[0] - 0.5]
        rec["said"] = [f"{code}: {detail}" for code, detail in said[:6]]
        rec["said_n"] = len(said)
        rec["said_rules"] = dict(Counter(rule(d) if c != "BLOCKED_WAIT" else "blocked"
                                         for c, d in said))
        self.records.append(rec)
        self.open = None

    def ask(self, job) -> tuple[str, str]:
        """다음 다리와 그 다리가 지금 막힌 이유(안 막혔으면 빈 문자열)."""
        tr, m = self.w.traffic, self.w.traffic._robots[CLEANER]
        if job.goal_id is not None:
            kind = job.leg.kind if job.leg is not None else "?"
            return f"goal:{kind}", "blocked for" if job.blocked_since is not None else ""
        if job.homing or job.stage == "back":
            leaving = job.escape_from if job.homing else ""
            leg, target = tr._back_leg(m, job, leaving), "home"
        elif job.stage == "lines" and (job.queue or job.waiting):
            k = job.queue[0] if job.queue else min(job.waiting)
            leg, target, leaving = tr._line_leg(m, job, k), f"line {k}", ""
            if leg is None:
                return target, "the joined path is not clear after rounding"
        else:
            return job.stage, ""
        why = tr._clean_conflict(m, leg, leaving)
        if not why:
            blockers = tr.grants.blockers(CLEANER, [tr._clean_plan.floor], list(leg.nodes), None)
            if blockers:
                who = sorted({h for hs in blockers.values() for h in hs})
                why = f"cannot take {sorted(blockers)} from {', '.join(who)}"
        if not why and job.yield_for:
            why = f"meets {job.yield_for}'s way (yielding)"
        return target, why

    def snapshot(self, job) -> dict:
        w, grants = self.w, self.w.grants()
        c, site = w.robots[CLEANER], w.site
        target, why = self.ask(job)
        named = NAMED.search(why)
        nodes = [n.strip(" '") for m in NODES.finditer(why) for n in (m[1] or m[2]).split(",")]
        rec = {"t": round(w.t, 1), "cleaner": [round(c.x, 3), round(c.y, 3)],
               "area": self.area(c.x, c.y), "stage": job.stage, "homing": job.homing,
               "refuge": job.refuge, "tucked": job.tuck is not None and job.goal_id is None,
               "yield_for": job.yield_for, "next": target, "why": why, "rule": rule(why),
               "by": named[0] if named else "", "nodes": [n for n in nodes if n in site.nodes],
               "holds": list(grants.nodes_of(CLEANER)), "transports": {}}
        waiting = grants.waiting()
        for n in self.transports:
            r, tm = w.robots[n], w.traffic._robots[n]
            if r.removed:
                continue
            node = min(site.nodes, key=lambda k: math.dist(site.node_pose(k), (r.x, r.y)))
            rec["transports"][n] = {
                "at": [round(r.x, 3), round(r.y, 3)], "node": node,
                "node_gap": round(math.dist(site.node_pose(node), (r.x, r.y)), 3),
                "goal_end": tm.goal.end if tm.goal is not None else None,
                "holds": list(grants.nodes_of(n)), "waits": list(waiting.get(n, ())),
                "o_in_gap": (round(math.dist(self.o_in, (r.x, r.y)), 3)
                             if self.o_in is not None else None),
                "standing": self.standing(n),
                "blocked": bool(r.run is not None and getattr(r.run, "blocked", False))}
        return rec

    def result(self) -> dict:
        self.close()
        return {"records": self.records,
                "transport_waits": {n: {k: round(v, 1) for k, v in c.items()}
                                    for n, c in self.waits.items()},
                "transport_waits_by_node": {n: {k: round(v, 1) for k, v in c.items()}
                                            for n, c in self.by_node.items()},
                "transport_waits_by_cause": {n: {k: round(v, 1) for k, v in c.items()}
                                             for n, c in self.by_cause.items()}}


# ---- 첫 바퀴 사건: 시각이 아니라 사건 순서로 자른다(같은 걸음에 다음 바퀴가 시작될 수 있다) ----
def first_lap(ev):
    start = next((i for i, (_, e) in enumerate(ev)
                  if e.code == "CLEAN_LAP_START" and "lap 1," in e.detail), None)
    if start is None:
        return [], None
    end = next((i for i in range(start, len(ev)) if ev[i][1].code == "CLEAN_LAP_DONE"
                and ev[i][1].detail.startswith("lap 1 ")), None)
    if end is None:
        return ev[start:], None
    return ev[start:end + 1], ev[end]


# ---- 판 하나 ----
def run_one(name: str, layout: str, kind: str, extra: dict, seed: int, maps=None,
            trace: bool = False, rng_per_robot: bool = False) -> dict:
    from fake_robots.world.world import ZoneWorld
    from fleet_core.coverage import covered_by

    robots = {} if kind == ALONE else dict(TRANSPORTS)
    if kind != NO_CLEANER:
        robots[CLEANER] = "P-1"
    kwargs = {"orders": []} if kind == ALONE else {}
    w = ZoneWorld(layout=(maps or {}).get(layout, layout), seed=seed, robots=robots, overrides=dict(extra),
                  cleaners=() if kind == NO_CLEANER else (CLEANER,), rng_per_robot=rng_per_robot, **kwargs)
    cleaning = kind != NO_CLEANER
    transports = [n for n in robots if n != CLEANER]
    job = w.traffic._cleaners.get(CLEANER) if cleaning else None
    orders_end = None if transports else 0.0
    lap_done = not cleaning
    min_gap, trails, trail = math.inf, [], []
    # 가장자리 한 바퀴: 받은 위치 자취(줄·우회·가장자리)와 가장자리 다리 동안 참 위치의 벽 거리
    floor_trails, floor_trail, edge_wall = [], [], math.inf
    seen = 0
    was_blocked = dict.fromkeys(transports, False)
    blocked_onsets = Counter()

    last_event, stalled = 0.0, None
    tracer = Trace(w, transports, cleaning) if trace else None
    # 로봇이 알린 길(move_plan)의 수와, 관제가 띠를 그릴 때 그 길을 쓴 횟수
    plans = Counter()
    told, nav_way = w.manager.on_move_plan, w.traffic._nav_way

    def on_move_plan(robot, order_id, seq_id, points):
        plans["sent" if points else "cleared"] += 1
        plans["points_max"] = max(plans["points_max"], len(points))
        told(robot, order_id, seq_id, points)

    def used(m):
        way = nav_way(m)
        plans["used"] += way is not None
        return way

    w.manager.on_move_plan, w.traffic._nav_way = on_move_plan, used
    while w.t < LIMIT_S:
        n_events = len(w.events)
        w.step()
        if tracer is not None:
            tracer.step()
        if len(w.events) > n_events:
            last_event = w.t
        elif w.t - last_event > STALL_S:
            stalled = last_event
            break
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if cleaning and not lap_done:
            lap_done = any(e.code == "CLEAN_LAP_DONE" for _, e in w.events[seen:])
            seen = len(w.events)
        # 청소 로봇: 첫 바퀴 줄·우회 중 관제가 받은 위치, 운반 로봇과의 실제 최소 거리
        if cleaning:
            c, got = w.robots[CLEANER], w.traffic._robots[CLEANER]
            for n in transports:
                r = w.robots[n]
                if not r.removed:
                    min_gap = min(min_gap, math.dist((c.x, c.y), (r.x, r.y)))
            on_line = (job.lap == 1 and job.goal_id is not None and job.leg is not None
                       and job.leg.kind in ("line", "detour"))
            if on_line:
                if not trail or math.dist(trail[-1], (got.x, got.y)) >= TRAIL_STEP_M:
                    trail.append((got.x, got.y))
            elif trail:
                trails.append(trail)
                trail = []
            sweeping = (job.lap == 1 and job.goal_id is not None and job.leg is not None
                        and job.leg.kind in ("line", "detour", "edge"))
            if sweeping:
                if not floor_trail or math.dist(floor_trail[-1], (got.x, got.y)) >= TRAIL_STEP_M:
                    floor_trail.append((got.x, got.y))
                if job.leg.kind == "edge":
                    x0, y0, x1, y1 = w.traffic._clean_plan.grid.box
                    edge_wall = min(edge_wall, c.x - x0, x1 - c.x, c.y - y0, y1 - c.y)
            elif floor_trail:
                floor_trails.append(floor_trail)
                floor_trail = []
        for n in transports:
            run = w.robots[n].run
            now_blocked = run is not None and getattr(run, "blocked", False)
            if now_blocked and not was_blocked[n]:
                blocked_onsets[n] += 1
            was_blocked[n] = now_blocked
        if orders_end is not None and lap_done:
            break
    if trail:
        trails.append(trail)
    if floor_trail:
        floor_trails.append(floor_trail)

    out = {"condition": name, "layout": layout, "kind": kind, "seed": seed, "overrides": extra,
           "t_end": w.t, "orders_end": orders_end, "guard_stops": w.guard_stops,
           "stalled_at": stalled,
           # 막혔을 때 누가 무엇을 쥐고 무엇을 기다리나
           "stall_state": None if stalled is None else {
               "cleaner_stage": job.stage if job else None,
               "held": {n: list(w.grants().nodes_of(n)) for n in robots},
               "waiting": {n: list(v) for n, v in w.grants().waiting().items()}},
           "min_gap": round(min_gap, 4) if math.isfinite(min_gap) else None}
    viol = list(w.violations)
    out["violations"] = [f"{v.code} {v.robot} {v.t:.1f}" for v in viol]
    out["violations_cleaner"] = sum(v.robot == CLEANER or CLEANER in v.detail for v in viol)
    out["i5_standing"] = sum(v.code == "I5_STANDING" for v in viol)
    tev = Counter(e.code for _, e in w.events if e.robot in transports)
    out["transport_blocked_events"] = sum(tev[c] for c in TRANSPORT_BLOCK)
    out["transport_yield_events"] = sum(tev[c] for c in TRANSPORT_YIELD)
    out["transport_blocked_onsets"] = sum(blocked_onsets.values())
    out["move_plans"] = {k: plans[k] for k in ("sent", "cleared", "points_max", "used")}
    if tracer is not None:
        out["trace"] = tracer.result()
    if not cleaning:
        return out
    cev = Counter(e.code for _, e in w.events if e.robot == CLEANER)
    cev["BACKUP"] = sum(e.code == "CLEAN_YIELD" and e.detail.startswith("backs up")
                        for _, e in w.events if e.robot == CLEANER)
    out["clean_yield_events"] = {c: cev[c] for c in CLEAN_YIELD_CODES}
    # 집으로 간 까닭과 운반 로봇 경로가 바뀌어 비키기를 다시 정한 횟수
    mine = [e for _, e in w.events if e.robot == CLEANER]
    homes = [e.detail for e in mine if e.code == "CLEAN_HOME"]
    out["clean_home_why"] = {"no_place": sum("cannot yield" in d for d in homes),
                             "still_meets": sum("still meets it" in d for d in homes),
                             "other": sum("cannot yield" not in d and "still meets it" not in d
                                          for d in homes)}
    yields = [e.detail for e in mine if e.code == "CLEAN_YIELD"]
    out["way_changed"] = {"gave_up": sum(d.startswith("gives up the way") for d in yields),
                          "again": sum(d.endswith("its way changed") for d in yields)}

    # ---- 첫 바퀴: 끝, 미룸 원인, 덮은 비율 ----
    lap, done = first_lap([(t, e) for t, e in w.events if e.robot == CLEANER])
    causes, lines = Counter(), Counter()
    for _, e in lap:
        if e.code in ("CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED"):
            reason = cause(e.detail)
            causes[reason] += 1
            lines[(" ".join(e.detail.split()[:2]), reason)] += 1
    out["defer_causes"] = {c: causes[c] for c in CAUSE_NAMES}
    out["deferrals"] = sum(causes.values())
    out["defer_lines"] = {f"{k}:{r}": v for (k, r), v in sorted(lines.items())}
    out["cleaner_blocked_wait"] = sum(e.code == "BLOCKED_WAIT" for _, e in lap)
    plan = w.traffic._clean_plan
    hit = covered_by(plan.grid, plan.params, trails) if trails else None
    out["covered_received"] = (round(float((hit & plan.free).sum() / plan.free.sum()), 4)
                               if hit is not None else 0.0)
    floor = covered_by(plan.grid, plan.params, floor_trails) if floor_trails else None
    out["floor_received"] = (round(float((floor & plan.grid.floor).sum()
                                         / plan.grid.floor.sum()), 4)
                             if floor is not None else 0.0)
    out["edges_total"] = len(plan.edges)
    out["edges_done"] = sum(e.code == "CLEAN_EDGE_LEG_DONE" for _, e in lap)
    out["edge_min_wall"] = round(edge_wall, 4) if math.isfinite(edge_wall) else None
    if done:
        m = LAP.search(done[1].detail)
        out.update(lap_s=float(m[1]), lines_done=int(m[2]), lines_total=int(m[3]),
                   lap_deferrals=int(m[4]),
                   skipped=[int(x) for x in m[5].split(",") if x.strip()],
                   covered_planned=float(m[6]))
    else:
        out.update(lap_s=None, lines_done=len(job.done), lines_total=len(job.segs),
                   lap_deferrals=sum(job.deferrals.values()), skipped=sorted(job.skipped),
                   covered_planned=None)
    return out


def _run(args):
    return run_one(*args)


# ---- 조건별 요약 ----
def mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def summarize(runs: list[dict]) -> list[dict]:
    base = {(r["layout"], r["seed"]): r["orders_end"] for r in runs if r["kind"] == NO_CLEANER}
    rows = []
    for name in dict.fromkeys(r["condition"] for r in runs):
        rs = sorted((r for r in runs if r["condition"] == name), key=lambda r: r["seed"])
        row = {"condition": name, "layout": rs[0]["layout"], "kind": rs[0]["kind"],
               "overrides": rs[0]["overrides"], "seeds": [r["seed"] for r in rs]}
        delays = [r["orders_end"] - base[(r["layout"], r["seed"])]
                  for r in rs if r["kind"] == FLEET and r["orders_end"] is not None
                  and base.get((r["layout"], r["seed"])) is not None]
        row["orders_end"] = mean(r["orders_end"] for r in rs)
        row["orders_unfinished"] = sum(r["orders_end"] is None for r in rs)
        row["stalled"] = [r["seed"] for r in rs if r["stalled_at"] is not None]
        row["delay_mean"] = mean(delays)
        row["delay_max"] = max(delays) if delays else None
        row["violations"] = sum(len(r["violations"]) for r in rs)
        row["violations_cleaner"] = sum(r["violations_cleaner"] for r in rs)
        row["i5_standing"] = sum(r["i5_standing"] for r in rs)
        row["guard_stops"] = sum(r["guard_stops"] for r in rs)
        for key in ("transport_blocked_events", "transport_yield_events",
                    "transport_blocked_onsets"):
            row[key] = sum(r[key] for r in rs)
        if rs[0]["kind"] != NO_CLEANER:
            row["lines_done"] = [r["lines_done"] for r in rs]
            row["lines_total"] = rs[0]["lines_total"]
            row["deferrals"] = [r["deferrals"] for r in rs]
            row["causes"] = {c: sum(r["defer_causes"][c] for r in rs) for c in CAUSE_NAMES}
            row["skipped"] = [len(r["skipped"]) for r in rs]
            row["covered_received"] = mean(r["covered_received"] for r in rs)
            row["covered_planned"] = mean(r["covered_planned"] for r in rs)
            row["floor_received"] = mean(r["floor_received"] for r in rs)
            row["edges_done"] = [r["edges_done"] for r in rs]
            row["edges_total"] = rs[0]["edges_total"]
            walls = [r["edge_min_wall"] for r in rs if r["edge_min_wall"] is not None]
            row["edge_min_wall"] = min(walls) if walls else None
            row["lap_s"] = mean(r["lap_s"] for r in rs)
            row["laps_unfinished"] = sum(r["lap_s"] is None for r in rs)
            gaps = [r.get("min_gap") for r in rs]
            row["min_gap"] = min((g for g in gaps if g is not None), default=None)
            row["clean_yield_events"] = {c: sum(r["clean_yield_events"][c] for r in rs)
                                         for c in CLEAN_YIELD_CODES}
        rows.append(row)
    return rows


def _f(value, digits=1) -> str:
    return "-" if value is None else f"{value:.{digits}f}"


def _span(values) -> str:
    return f"{min(values)}~{max(values)}" if min(values) != max(values) else str(values[0])


def markdown(rows: list[dict]) -> str:
    lines = ["| 조건 | 바꾼 값 | 끝낸 줄 | 미룸 | R1 | R2 | R3 | R4 | take | path | BLOCKED | meet "
             "| wait | 기타 "
             "| 포기 줄 | 덮은 비율(받은 위치) | 첫 바퀴 s | 주문 끝 s | 지연 평균/최대 s "
             "| 최소 거리 m | 위반(청소) | I5 | 운반 BLOCKED 사건/멈춤 | 운반 양보·기다림 "
             "| 비키기/후진/집/STUCK/기다림 | 가장자리 다리 | HALL 바닥(받은 위치) "
             "| 가장자리 벽 최소 m |",
             "|" + "---|" * 28]
    for r in rows:
        changed = ", ".join(f"{k.replace('clean_', '')}={v}" for k, v in r["overrides"].items())
        changed = changed or "-"
        tail = (f"| {_f(r['orders_end'])}"
                + (f" ({r['orders_unfinished']} 못 끝냄)" if r["orders_unfinished"] else "")
            + (f" 막힘 seed {r['stalled']}" if r["stalled"] else "")
                + f" | {_f(r['delay_mean'])}/{_f(r['delay_max'])} ")
        if r["kind"] == NO_CLEANER:
            lines.append(f"| {r['condition']} | {changed} |" + " - |" * 15 + tail[1:]
                         + f"| - | {r['violations']}(-) | {r['i5_standing']} "
                         f"| {r['transport_blocked_events']}/{r['transport_blocked_onsets']} "
                         f"| {r['transport_yield_events']} | - | - | - | - |")
            continue
        c = r["causes"]
        lines.append(
            f"| {r['condition']} | {changed} | {_span(r['lines_done'])}/{r['lines_total']} "
            f"| {_span(r['deferrals'])} | " + " | ".join(str(c[k]) for k in CAUSE_NAMES)
            + f" | {_span(r['skipped'])} | {_f(r['covered_received'], 3)} | {_f(r['lap_s'])}"
            + (f" ({r['laps_unfinished']} 못 끝냄)" if r["laps_unfinished"] else "")
            + f" {tail}| {_f(r['min_gap'], 3)} | {r['violations']}({r['violations_cleaner']}) "
            f"| {r['i5_standing']} | {r['transport_blocked_events']}/"
            f"{r['transport_blocked_onsets']} | {r['transport_yield_events']} "
            f"| {'/'.join(str(v) for v in r['clean_yield_events'].values())} "
            f"| {_span(r['edges_done'])}/{r['edges_total']} | {_f(r['floor_received'], 3)} "
            f"| {_f(r['edge_min_wall'], 3)} |")
    return "\n".join(lines)


def map_line(layouts, maps) -> str:
    """표 머리: 쓴 지도 파일과 그 내용의 sha1 앞 10자리."""
    from fleet_core.fleet_map.fleet_map import DATA
    parts = []
    for layout in sorted(layouts):
        path = Path(maps.get(layout, DATA / f"fleet_map_{layout}.yaml"))
        digest = hashlib.sha1(path.read_bytes()).hexdigest()[:10]
        parts.append(f"{layout} = `{path}` (sha1 {digest})")
    return "지도: " + ", ".join(parts)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-c", "--conditions", nargs="+", choices=NAMES, default=NAMES)
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3, 4, 5])
    ap.add_argument("--jobs", type=int, default=0, help="프로세스 수(0: CPU 수)")
    ap.add_argument("--json", type=Path, help="판마다 결과와 요약을 쓸 json")
    ap.add_argument("--md", type=Path, help="표를 쓸 md")
    ap.add_argument("--map", action="append", default=[], metavar="LAYOUT=PATH",
                    help="배치 이름 대신 쓸 지도 yaml (예: v7=pc/fleet_core/fleet_core/data/"
                         "fleet_map_v7.yaml). 여러 번 줄 수 있다")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", dest="sets",
                    help="모든 조건에 더할 관제 파라미터(예: clean_band_from_plan=true). 여러 번 줄 수 있다")
    ap.add_argument("--trace", action="store_true",
                    help="STUCK과 5 s 넘는 청소 대기마다 막은 이유와 운반 로봇 상태를 json에 적는다")
    ap.add_argument("--rng-per-robot", action="store_true",
                    help="로봇마다 난수를 따로 쓴다(청소 판단만 바꾼 칸끼리 운반 로봇 흔들림을 맞춘다). 기본은 하나를 같이 씀")
    args = ap.parse_args(argv)
    chosen = [c for c in CONDITIONS if c[0] in args.conditions]
    # 지연을 재려면 같은 배치의 청소 없음 판이 있어야 한다
    for layout in {c[1] for c in chosen}:
        if not any(c[1] == layout and c[2] == NO_CLEANER for c in chosen):
            chosen.insert(0, next(c for c in CONDITIONS if c[1] == layout and c[2] == NO_CLEANER))
    maps = dict(pair.split("=", 1) for pair in args.map)
    import yaml
    more = {key: yaml.safe_load(value) for key, value in (pair.split("=", 1) for pair in args.sets)}
    chosen = [(*c[:3], {**c[3], **more}) for c in chosen]
    tasks = [(*c, seed, maps, args.trace, args.rng_per_robot) for c in chosen for seed in args.seeds]
    with ProcessPoolExecutor(max_workers=args.jobs or None) as pool:
        runs = list(pool.map(_run, tasks))
    rows = summarize(runs)
    table = map_line({c[1] for c in chosen}, maps) + "\n\n" + markdown(rows)
    print(table)
    if args.md:
        args.md.write_text(table + "\n", encoding="utf-8")
    if args.json:
        args.json.write_text(json.dumps({"rng_per_robot": args.rng_per_robot, "runs": runs, "rows": rows}, ensure_ascii=False,
                                        indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
