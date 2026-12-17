"""홀에서는 미리 서지 않기(clean_no_prewait) 헤드리스: 끔과 켬을 같은 seed로, 도킹 3 s와 26 s에서 견준다.

    python3 results/2026-12-17/clean_wait/run_prewait.py --seeds 301-310 --out prewait
    python3 results/2026-12-17/clean_wait/run_prewait.py --report prewait     # 저장한 결과로 표 · 판정만 다시
    ... --seeds 301-310 --out prewait_recount · --seeds 311-320 --cells 끔 "미리 안 섬" --out prewait_confirm   # 고친 측정

장면 · 프로필 · 선 시간 나누기는 run_wait.py, 운반 로봇이 선 시간은 run_pass.py와 같다.
기록용 칸 "글자 그대로": 운반 로봇이 정해진 길(follow_path · 후진)로 지나는 구간과 겹치는 줄도 미리 막지 않는다(도구에서만 바꿈).
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
from collections import Counter

import run_pass as rp
import run_wait as rw
from run_wait import CLEANER, HERE, OFF

ON, LITERAL = "미리 안 섬", "글자 그대로"
CELLS = (OFF, ON, LITERAL)
DOCKS = rp.DOCKS
# 판정하는 이름: seed, 칸, 운반 로봇이 선 시간을 재는 열쇠(README "측정 고침")
VERDICTS = {"prewait": (range(301, 311), CELLS, "carrier_stand_s"), "prewait_recount": (range(301, 311), CELLS, "carrier_blocked_s"),
            "prewait_confirm": (range(311, 321), (OFF, ON), "carrier_blocked_s")}


def literal(t):
    """정해진 길과 겹치는 줄도 미리 막지 않는다(요청 글자 그대로). 스위치에는 없는 모습이라 도구에서만 만든다."""
    t._on_fixed_way = lambda pts: False


class Probe(rp.Probe):
    """run_pass.py의 것에, 멍청한 대기와 운반 로봇이 청소 로봇 앞에서 선 횟수를 더 잰다."""

    cell = ON

    def __init__(self, w):
        super().__init__(w)
        if self.cell == LITERAL:
            literal(self.t)
        self.needless, self.stops, self.near = 0.0, [], dict.fromkeys(self.carriers)
        self.seen = None
        self.held_up, self.held_by = dict.fromkeys(self.carriers, 0.0), Counter()

    def standing(self, stand):
        """멍청한 대기: 운반 로봇 때문에 섰는데 어느 운반 로봇도 clean_yield_near_m(0.30 m) 안에 없는 시간."""
        total = sum(stand.sum[k] for k in rw.BY_CARRIER)
        if self.seen is not None and total > self.seen:
            here = self.w.robots[CLEANER].pose
            if min(math.dist(here, self.w.robots[n].pose) for n in self.carriers) > self.t.params.clean_yield_near_m:
                self.needless += total - self.seen
        self.seen = total

    def step(self):
        before = dict(self.stood)
        super().step()
        for n in self.carriers:
            r, c = self.w.robots[n], self.w.robots[CLEANER]
            gap = math.dist(r.pose, c.pose)
            stood = self.stood[n] > before[n] and gap <= rp.NEAR_ROBOT_M
            # 고친 측정: 받은 길 끝에서 다음 구간을 기다리며 선 것은, 그 구간을 청소 로봇이 막을 때만 센다
            if self.stood[n] > before[n]:
                nodes = self._held_by_cleaner(n)
                if nodes or not getattr(r.run, "waiting", False):
                    self.held_up[n] += self.w.dt
                    self.held_by[sorted(nodes)[0] if nodes else "앞이 막힘"] += self.w.dt
            if not stood:
                self.near[n] = None
            elif self.near[n] is None:
                self.near[n] = {"t": round(self.w.t, 1), "robot": n, "gap": gap, "mode": self._mode(n)}
                self.stops.append(self.near[n])
            else:
                self.near[n]["gap"] = min(self.near[n]["gap"], gap)

    def _mode(self, n) -> str:
        route = self.t._robots[n].route
        return route.edges[route.done].mode if route is not None and route.done < len(route.edges) else "-"

    def result(self) -> dict:
        return {**super().result(), "needless_s": round(self.needless, 1),
                "carrier_blocked_s": {n: round(s, 1) for n, s in self.held_up.items()},
                "carrier_blocked_by": {k: round(s, 1) for k, s in self.held_by.items()},
                "carrier_stops": [{**s, "gap": round(s["gap"], 3)} for s in self.stops]}


# ---- 표와 판정(기준: README.md "홀에서는 미리 서지 않기") ----
def same_off(off) -> bool:
    """끔 판이 앞 판의 끔 기록과 벽시계 말고 모두 같은가."""
    old = [json.loads(line) for line in (HERE / "pass.jsonl").read_text(encoding="utf-8").splitlines()]
    was = {(r["dock_s"], r["seed"]): r for r in old if r["cell"] == OFF}
    return all(r[k] == v for r in off for k, v in was[r["dock_s"], r["seed"]].items() if k != "wall_s")


def blocked_s(r, key="carrier_blocked_s") -> float:
    return sum(r[key].values())


def judge(on, off, key):
    wait = rw.paired(on, off, rw.by_carrier)
    mine = rw.paired(on, off, lambda r: blocked_s(r, key))
    thr, tim = (st.mean(map(f, on)) / st.mean(map(f, off)) - 1 for f in (rw.rate, rw.order_mean))
    safe = rw.judge(on, off)[2]
    better = (f"개선: 운반 로봇 때문에 청소 로봇이 선 시간 {wait[0]:+.1f} ± {wait[1]:.1f} s(2SE 넘게 줄어야 함)", wait[0] < -2 * wait[1])
    return better, [
        (f"손해 없음: 주문/분 {thr:+.1%}(-20 % 안), 주문 시간 {tim:+.1%}(+20 % 안)", thr >= -0.20 and tim <= 0.20),
        (f"손해 없음: 청소 로봇 때문에 운반 로봇이 선 시간 {mine[0]:+.1f} ± {mine[1]:.1f} s(2SE 넘게 늘지 않음)", mine[0] <= 2 * mine[1]), safe]


def table(q, cells) -> list:
    means = [("운반 로봇 때문에 청소 로봇이 선 시간(s)", rw.by_carrier, 1),
             *((f"· {k}(s)", lambda r, k=k: r["stand_s"][k], 1) for k in rw.BY_CARRIER),
             ("그중 멍청한 대기(운반 로봇이 모두 0.30 m 밖, s)", lambda r: r["needless_s"], 1),
             ("그 밖: 가는 중 섬(s)", lambda r: r["stand_s"][rw.GOING], 1),
             ("청소 로봇 때문에 운반 로봇이 선 시간(s, 두 대 합, 처음 정의)", rp.carrier_s, 1),
             *([("청소 로봇 때문에 운반 로봇이 선 시간(s, 두 대 합, 고친 정의)", blocked_s, 1)]
               if all("carrier_blocked_s" in r for c in cells for r in q[c]) else []),
             ("청소 바퀴 시간(s)", rw.lap_s, 1), ("덮은 비율", lambda r: r["covered"], 4), ("주문/분", rw.rate, 4),
             ("주문 시간(s)", rw.order_mean, 1)]
    rows = ["| 잰 것(판마다 평균, 괄호는 끔과의 차 ± 표준오차) | " + " | ".join(cells) + " |", "|" + "---|" * (len(cells) + 1)]
    for name, f, n in means:
        row = [f"{st.mean(map(f, q[OFF])):.{n}f}"]
        for c in cells[1:]:
            d, e = rw.paired(q[c], q[OFF], f)
            row.append(f"{st.mean(map(f, q[c])):.{n}f} ({d:+.{n}f} ± {e:.{n}f})")
        rows.append(f"| {name} | " + " | ".join(row) + " |")
    counts = [("비키기(CLEAN_YIELD)", lambda r: r["codes"]["CLEAN_YIELD"]), ("집으로 감(CLEAN_HOME)", lambda r: r["codes"]["CLEAN_HOME"]),
              ("줄 앞 기다림(CLEAN_LINE_WAIT)", lambda r: r["codes"]["CLEAN_LINE_WAIT"]),
              ("줄 미룸 · 넘김", lambda r: r["codes"]["CLEAN_LINE_DEFERRED"] + r["codes"]["CLEAN_LINE_SKIPPED"]),
              ("CLEAN_STUCK", lambda r: r["codes"]["CLEAN_STUCK"]),
              ("운반 로봇이 청소 로봇 앞에서 선 횟수", lambda r: len(r["carrier_stops"])),
              ("· 그중 정해진 길에서", lambda r: sum(s["mode"] in ("follow_path", "retreat") for s in r["carrier_stops"])),
              ("위반", lambda r: len(r["violations"])), ("몸 닿기 직전 멈춤", lambda r: r["guard_stops"]),
              ("몸이 겹친 걸음", lambda r: r["touch_steps"]), ("격리", lambda r: len(r["isolated"])),
              ("주문 못 끝낸 판", lambda r: r["orders_end"] is None), ("바퀴 못 끝낸 판", lambda r: r["lap_s"] is None)]
    rows += ["", "| 센 것(모든 판의 합) | " + " | ".join(cells) + " |", "|" + "---|" * (len(cells) + 1)]
    rows += [f"| {name} | " + " | ".join(str(sum(map(f, q[c]))) for c in cells) + " |" for name, f in counts]
    rows.append("| 최소 중심 / 몸 거리(m) | " + " | ".join(
        f"{min(r['min_centre'] for r in q[c]):.3f} / {min((r['min_body'] for r in q[c] if r['min_body'] is not None), default=math.nan):.3f}"
        for c in cells) + " |")
    return rows


def report(runs, name: str) -> str:
    verdict = name in VERDICTS
    want_seeds, want_cells, key = VERDICTS.get(name, ((), CELLS, "carrier_blocked_s"))
    runs = json.loads(json.dumps(runs))  # 방금 돌린 판도 저장한 판과 같은 자료형으로
    rows, checks, better = [], [], []
    for dock in DOCKS:
        mine = [r for r in runs if r["dock_s"] == dock]
        by = {(r["cell"], r["seed"]): r for r in mine}
        seeds = sorted({s for c, s in by if c == OFF} & {s for c, s in by if c == ON})
        if not seeds:
            continue
        cells = [c for c in CELLS if all((c, s) in by for s in seeds)]
        q = {c: [by[c, s] for s in seeds] for c in cells}
        rows += [f"## 도킹 {dock:g} s ±{rw.DOCK_SPREAD:.0%}, seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}판)", "", *table(q, cells), ""]
        for c in cells:
            why, held = Counter(), Counter()
            for r in q[c]:
                why.update(r["stand_why"])
                held.update(r.get("carrier_blocked_by", r["carrier_stand_by"]))
            rows += [f"- {c}, 청소 로봇이 선 까닭(판마다 평균 s): " + ", ".join(f"{k} {v / len(seeds):.1f}" for k, v in why.most_common(7)),
                     f"- {c}, 운반 로봇이 청소 로봇 때문에 선 곳(판마다 평균 s): "
                     + (", ".join(f"{k} {v / len(seeds):.1f}" for k, v in held.most_common(6)) or "없음")]
            rows += [f"- 위반({c}, seed {r['seed']}): {v}" for r in q[c] for v in r["violations"]]
        rows.append("")
        if verdict:
            full = seeds == list(want_seeds) and cells == list(want_cells)
            checks.append((dock, f"판: seed {want_seeds[0]} ~ {want_seeds[-1]}, 칸 {len(cells)}/{len(want_cells)}", full))
            if want_seeds[0] == 301:
                checks.append((dock, f"회귀: 끔 {len(seeds)}판이 pass.jsonl과 같음", same_off(q[OFF])))
        if len(seeds) > 1:
            first, rest = judge(q[ON], q[OFF], key)
            better.append((dock, *first))
            checks += [(dock, *c) for c in rest]
        bad = rw.stopped(mine, ON)
        if bad:
            checks.append((dock, f"같은 실패 두 번({bad})으로 멈춤", False))
        if rw.stopped(mine, LITERAL):
            rows += [f"기록용 칸 {LITERAL}: 같은 실패 두 번({rw.stopped(mine, LITERAL)})으로 멈춤", ""]
    if not verdict:
        return "\n".join([*rows, "판정에 쓰지 않는 기록이다."])
    ok = len(better) == len(DOCKS) and any(g for _, _, g in better) and all(g for _, _, g in checks)
    rows += [f"## 판정({ON}): {'통과' if ok else '미달'}" + ("" if name == "prewait" else " (prewait_recount · prewait_confirm이 둘 다 통과해야 Gazebo 주문 판으로 감)"), "",
             f"개선(두 조건 중 하나 이상): {'통과' if any(g for _, _, g in better) else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'예' if good else '아니오'}" for d, name, good in better), "",
             f"손해 없음 · 안전(두 조건 모두): {'통과' if all(g for _, _, g in checks) else '미달'}",
             *(f"- 도킹 {d:g} s {name}: {'통과' if good else '미달'}" for d, name, good in checks)]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="301-310")
    ap.add_argument("--out", default="prewait")
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=CELLS)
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
                for cell in args.cells:
                    if (cell, seed, dock) in have or rw.stopped([r for r in runs if r["dock_s"] == dock], cell):
                        continue
                    Probe.cell = cell
                    r = rw.run(cell, seed, params, scene, dock, Probe)
                    runs.append(r)
                    with log.open("a", encoding="utf-8") as f:
                        f.write(json.dumps(r, ensure_ascii=False) + "\n")
                    print(f"도킹 {dock:g} s {cell} seed {seed}: 선 시간 {rw.by_carrier(r):.1f}(멍청 {r['needless_s']}), 바퀴 {r['lap_s']}, "
                          f"운반이 선 {rp.carrier_s(r):.1f}({len(r['carrier_stops'])}번), 덮음 {r['covered']}, 주문 {r['shipped']}/{r['orders']}, "
                          f"위반 {len(r['violations'])}, 직전 멈춤 {r['guard_stops']}, 벽시계 {r['wall_s']} s", flush=True)
    text = report(runs, log.stem)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
