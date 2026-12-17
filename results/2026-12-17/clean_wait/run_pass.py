"""예약 지점 먼저 지나가기(clean_pass_held) 헤드리스: 끔과 켬을 같은 seed로, 도킹 3 s와 26 s에서 견준다.

    python3 results/2026-12-17/clean_wait/run_pass.py --seeds 301-310 --out pass
    python3 results/2026-12-17/clean_wait/run_pass.py --report pass          # 저장한 결과로 표 · 판정만 다시

장면 · 프로필 · 선 시간 나누기는 run_wait.py와 같다. 여기서는 운반 로봇이 청소 로봇 때문에 선 시간과 먼저 지나간 기록을 더 잰다.
한 프로세스로 한 판씩 돌고, 판마다 <out>.jsonl에 덧붙이며, 있는 판은 건너뛴다.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import statistics as st
from collections import Counter

import run_wait as rw
from run_wait import CLEANER, HERE, OFF

ON = "켬"
CELLS = (OFF, ON)
GAMES = 10  # 판정에 쓰는 칸 · 조건마다 판 수
DOCKS = (3.0, 26.0)
NEAR_ROBOT_M = 0.45  # 달리다 선 운반 로봇의 까닭으로 볼 가장 가까운 로봇 거리(tools/cleaner_defer_sweep.py와 같다)
# 닦다가 멈춘 까닭
LATE, CLOSE, OTHER = "예상 시간", "다가옴", "그 밖"


class Probe:
    """운반 로봇이 청소 로봇 때문에 선 시간과, 먼저 지나간 다리마다의 기록. 관제 판단은 바꾸지 않는다."""

    def __init__(self, w):
        self.w, self.t = w, w.traffic
        self.job, self.me = self.t._cleaners[CLEANER], self.t._robots[CLEANER]
        self.carriers = [n for n in w.robots if n != CLEANER]
        self.last = {n: (w.robots[n].pose, w.robots[n].yaw) for n in self.carriers}
        self.stood, self.by = dict.fromkeys(self.carriers, 0.0), Counter()
        self.passes, self.now = [], None
        make_way = self.t._clean_make_way

        def making(m, other, why):
            leg, goal = self.job.leg, self.job.goal_id
            done = make_way(m, other, why)
            if leg is not None and leg.passing and goal is not None and self.job.goal_id != goal:
                kind = LATE if " comes in " in why or "arrival time" in why or "docking" in why else (
                    CLOSE if "closes in" in why else OTHER)
                self._stop(kind, why)
            return done

        self.t._clean_make_way = making

    def _stop(self, kind, why):
        if self.now is not None and self.now["end"] is None:
            self.now.update(end="멈춤", stop=kind, why=why, end_t=round(self.w.t, 1))

    def _held_by_cleaner(self, n) -> list:
        want, holder = self.t._wants.get(n), self.w.grants().node_holder
        nodes = {*(want.nodes if want is not None else ()), *self.w.grants().waiting().get(n, ())}
        band = ["앞 띠"] if want is not None and getattr(want, "share", None) else []
        return [x for x in nodes if x in self.w.site.nodes and holder(x) == CLEANER] + band

    def _carriers(self):
        w, dt = self.w, self.w.dt
        for n in self.carriers:
            r, (pose, yaw) = w.robots[n], self.last[n]
            moved, turned = math.dist(pose, r.pose), abs(math.remainder(r.yaw - yaw, math.tau))
            self.last[n] = (r.pose, r.yaw)
            if moved >= rw.STILL_MPS * dt or turned >= rw.STILL_RPS * dt or (r.run is not None and r.run.kind == "dock"):
                continue
            nodes = self._held_by_cleaner(n)
            if not nodes and r.run is not None:
                gaps = {o: math.dist(r.pose, q.pose) for o, q in w.robots.items() if o != n and not q.removed}
                who = min(gaps, key=gaps.get, default=None)
                nodes = ["앞이 막힘"] if who == CLEANER and gaps[who] <= NEAR_ROBOT_M else []
            if nodes:
                self.stood[n] += dt
                self.by[sorted(nodes)[0]] += dt

    def _passing(self):
        leg, w = self.job.leg, self.w
        if leg is not None and leg.passing and self.job.goal_id is not None and (
                self.now is None or self.now["goal"] != self.job.goal_id):
            note = next(e.detail for _, e in reversed(w.events) if e.code == "CLEAN_PASS_HELD")
            nodes = [n for o in leg.passing for n in self.t._pass_nodes(leg.points, o)]
            self.now = {"goal": self.job.goal_id, "t": round(w.t, 1), "line": leg.line, "robots": list(leg.passing), "note": note,
                        "nodes": nodes, "min_gap": math.inf, "eta_min": None, "eta_left": None, "end": None, "stop": "", "why": ""}
            self.passes.append(self.now)
        p = self.now
        if p is None or p.get("out"):
            return
        here, reach = w.robots[CLEANER].pose, self.t.params.clean_reach_m
        p["min_gap"] = min(p["min_gap"], *(math.dist(here, w.robots[o].pose) for o in p["robots"]))
        if p["end"] is None and (leg is None or self.job.goal_id != p["goal"]):
            p.update(end="다 닦음", end_t=round(w.t, 1))
        # 지점 둘레를 벗어날 때까지: 안에 있는 동안 마지막으로 본 도착 예상이 "빠질 때 남은 예상 시간"
        inside = [n for n in p["nodes"] if math.dist(here, w.site.node_pose(n)) <= reach]
        etas = [self.t.eta_to_point(o, *w.site.node_pose(n), reach) for o in p["robots"] for n in inside
                if w.grants().node_holder(n) == o]
        if etas and None not in etas:
            p["eta_left"] = round(min(etas), 1)
            p["eta_min"] = p["eta_left"] if p["eta_min"] is None else min(p["eta_min"], p["eta_left"])
        if p["end"] is not None and not inside:
            p["out"] = round(w.t, 1)

    def step(self):
        self._carriers()
        self._passing()

    def result(self) -> dict:
        return {"carrier_stand_s": {n: round(s, 1) for n, s in self.stood.items()},
                "carrier_stand_by": {k: round(v, 1) for k, v in self.by.most_common()},
                "passes": [{**p, "min_gap": round(p["min_gap"], 3)} for p in self.passes]}


# ---- 표와 판정(기준: README.md "예약 지점 먼저 지나가기") ----
def carrier_s(r):
    return sum(r["carrier_stand_s"].values())


def judge(on, off):
    """(이름, 통과) 목록과 개선 여부. 개선은 두 조건 가운데 하나면 되고 나머지는 두 조건 모두여야 한다."""
    better, harm, safe = rw.judge(on, off)
    d, e = rw.paired(on, off, carrier_s)
    return better, [(f"손해 없음: 운반 로봇이 청소 로봇 때문에 선 시간 {d:+.1f} ± {e:.1f} s(2SE 넘게 늘지 않음)", d <= 2 * e), harm, safe]


def table(q) -> list:
    means = [("운반 로봇 때문에 청소 로봇이 선 시간(s)", rw.by_carrier, 1),
             *((f"· {k}(s)", lambda r, k=k: r["stand_s"][k], 1) for k in rw.BY_CARRIER),
             *((f"그 밖: {k}(s)", lambda r, k=k: r["stand_s"][k], 1) for k in (rw.GOING, rw.DOCK, rw.REST)),
             ("청소 바퀴 시간(s)", rw.lap_s, 1), ("청소 로봇 때문에 운반 로봇이 선 시간(s, 두 대 합)", carrier_s, 1),
             ("덮은 비율", lambda r: r["covered"], 4), ("주문/분", rw.rate, 4), ("주문 시간(s)", rw.order_mean, 1)]
    rows = ["| 잰 것(판마다 평균) | 끔 | 켬 | 켬 − 끔(± 표준오차) |", "|---|---|---|---|"]
    for name, f, n in means:
        d, e = rw.paired(q[ON], q[OFF], f)
        rows.append(f"| {name} | " + " | ".join(f"{st.mean(map(f, q[c])):.{n}f}" for c in CELLS) + f" | {d:+.{n}f} ± {e:.{n}f} |")
    counts = [("비키기(CLEAN_YIELD)", lambda r: r["codes"]["CLEAN_YIELD"]), ("집으로 감(CLEAN_HOME)", lambda r: r["codes"]["CLEAN_HOME"]),
              ("줄 앞 기다림(CLEAN_LINE_WAIT)", lambda r: r["codes"]["CLEAN_LINE_WAIT"]),
              ("먼저 지나감(CLEAN_PASS_HELD)", lambda r: len(r["passes"])),
              ("· 다 닦음", lambda r: sum(p["end"] == "다 닦음" for p in r["passes"])),
              *((f"· 멈추고 비킴: {k}", lambda r, k=k: sum(p["stop"] == k for p in r["passes"])) for k in (LATE, CLOSE, OTHER)),
              ("위반", lambda r: len(r["violations"])), ("몸 닿기 직전 멈춤", lambda r: r["guard_stops"]),
              ("몸이 겹친 걸음", lambda r: r["touch_steps"]), ("격리", lambda r: len(r["isolated"])),
              ("주문 못 끝낸 판", lambda r: r["orders_end"] is None), ("바퀴 못 끝낸 판", lambda r: r["lap_s"] is None)]
    rows += ["", "| 센 것(모든 판의 합) | 끔 | 켬 |", "|---|---|---|"]
    rows += [f"| {name} | " + " | ".join(str(sum(map(f, q[c]))) for c in CELLS) + " |" for name, f in counts]
    rows.append("| 최소 중심 / 몸 거리(m) | " + " | ".join(
        f"{min(r['min_centre'] for r in q[c]):.3f} / {min((r['min_body'] for r in q[c] if r['min_body'] is not None), default=math.nan):.3f}"
        for c in CELLS) + " |")
    return rows


def passes(runs) -> list:
    got = [(r["seed"], p) for r in runs for p in r["passes"]]
    if not got:
        return ["", "먼저 지나간 적 없음."]
    rows = ["", "| seed | 때(s) | 줄 · 지점 | 보낼 때 | 끝 | 최소 거리(m) | 빠질 때 남은 예상(s) |", "|---|---|---|---|---|---|---|"]
    for seed, p in got:
        note = re.sub(r"^line \d+ before ", "", p["note"])
        end = p["end"] or "판 끝"
        rows.append(f"| {seed} | {p['t']} | {p['line']} · {', '.join(p['nodes'])} | {note} | {end}"
                    f"{f' ({p_why(p)})' if p['stop'] else ''} | {p['min_gap']:.2f} | {'–' if p['eta_left'] is None else p['eta_left']} |")
    return rows


def p_why(p) -> str:
    return f"{p['stop']}: {p['why']}"


def report(runs, verdict: bool) -> str:
    rows, checks, better = [], [], []
    for dock in DOCKS:
        by = {(r["cell"], r["seed"]): r for r in runs if r["dock_s"] == dock}
        seeds = sorted({s for c, s in by if c == OFF} & {s for c, s in by if c == ON})
        if not seeds:
            continue
        q = {c: [by[c, s] for s in seeds] for c in CELLS}
        rows += [f"## 도킹 {dock:g} s ±{rw.DOCK_SPREAD:.0%}, seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}판)", "", *table(q)]
        for c in CELLS:
            by_node = Counter()
            for r in q[c]:
                by_node.update(r["carrier_stand_by"])
            rows += ["", f"{c}: 운반 로봇이 청소 로봇 때문에 선 곳(판마다 평균 s): "
                     + (", ".join(f"{k} {v / len(seeds):.1f}" for k, v in by_node.most_common(8)) or "없음")]
            rows += [f"- 위반({c}, seed {r['seed']}): {v}" for r in q[c] for v in r["violations"]]
        rows += ["", "먼저 지나간 기록(켬):", *passes(q[ON]), ""]
        if verdict and len(seeds) != GAMES:
            checks.append((dock, f"판 수 {len(seeds)}(기준 {GAMES})", False))
        if len(seeds) > 1:
            first, rest = judge(q[ON], q[OFF])
            better.append((dock, *first))
            checks += [(dock, *c) for c in rest]
        bad = rw.stopped([r for r in runs if r["dock_s"] == dock], ON)
        if bad:
            checks.append((dock, f"같은 실패 두 번({bad})으로 멈춤", False))
    if not verdict:
        return "\n".join([*rows, "판정에 쓰지 않는 기록이다."])
    full = len(better) == len(DOCKS)
    ok = full and any(good for _, _, good in better) and all(good for _, _, good in checks)
    rows += [f"## 판정: {'통과(실물 판 후보)' if ok else '미달'}", "",
             f"개선(두 조건 중 하나 이상): {'통과' if any(g for _, _, g in better) else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'예' if good else '아니오'}" for d, name, good in better), "",
             f"손해 없음 · 안전(두 조건 모두): {'통과' if all(g for _, _, g in checks) else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'통과' if good else '미달'}" for d, name, good in checks)]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="301-310")
    ap.add_argument("--out", default="pass")
    ap.add_argument("--report", help="이 이름의 jsonl로 표만 만든다")
    args = ap.parse_args()
    log = HERE / f"{args.report or args.out}.jsonl"
    runs = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if not args.report:
        params, keys = rw.profile_params()
        print("profile:", keys, flush=True)
        lo, _, hi = args.seeds.partition("-")
        scene, have = rw.scenario(), {(r["cell"], r["seed"], r["dock_s"]) for r in runs}
        for dock in DOCKS:
            for seed in range(int(lo), int(hi or lo) + 1):
                for cell in CELLS:
                    if (cell, seed, dock) in have or rw.stopped([r for r in runs if r["dock_s"] == dock], cell):
                        continue
                    r = rw.run(cell, seed, params, scene, dock, Probe)
                    runs.append(r)
                    with log.open("a", encoding="utf-8") as f:
                        f.write(json.dumps(r, ensure_ascii=False) + "\n")
                    print(f"도킹 {dock:g} s {cell} seed {seed}: 선 시간 {rw.by_carrier(r):.1f}, 바퀴 {r['lap_s']}, 운반이 선 {carrier_s(r):.1f}, "
                          f"먼저 {len(r['passes'])}(멈춤 {sum(bool(p['stop']) for p in r['passes'])}), 덮음 {r['covered']}, "
                          f"주문 {r['shipped']}/{r['orders']}, 위반 {len(r['violations'])}, 벽시계 {r['wall_s']} s", flush=True)
    text = report(runs, log.stem == "pass")
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
