"""청소 로봇 대기 줄이기 헤드리스: 끔 · clean_yield_eta_s만 · clean_wait_near_m만 · 둘 다를 같은 seed로 견준다.

    python3 results/2026-12-17/clean_wait/run_wait.py --seeds 301-310 --out decide
    python3 results/2026-12-17/clean_wait/run_wait.py --report decide        # 저장한 결과로 표 · 판정만 다시

한 프로세스로 한 판씩 돈다(Gazebo 판과 같이 돌아도 되게). 판이 끝날 때마다 <out>.jsonl에 덧붙이고, 있는 판은 건너뛴다.
관제 파라미터는 실물 프로필(real_1217.conf + 실물에 더할 스위치)을 fleet_params.sh의 make_params로 바꾼 것이다.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import re
import statistics as st
import subprocess
import sys
import tempfile
import time
from collections import Counter
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pc/fleet_core"), str(ROOT / "sim/fake_robots")]

CLEANER = "pode3"
SWITCHES = "KEEPOUT_ESCAPE=1 CLEAN_PRIVATE_LEAVE=true CLEAN_PRIVATE_GOAL_M=0.25 CLEAN_SHARE=true"
ETA, NEAR = {"clean_yield_eta_s": 10.0}, {"clean_wait_near_m": 0.5}
OFF = "끔"
CELLS = {OFF: {}, "eta만": ETA, "near만": NEAR, "둘 다": {**ETA, **NEAR}}
# 판정 뒤 기록만: 대기를 무엇이 좌우하는지 본다(--cells로 부른다)
EXTRA = {"eta 5 s": {"clean_yield_eta_s": 5.0}, "eta 3 s": {"clean_yield_eta_s": 3.0}, "share 끔": {"clean_share": False}}
PASS = {"켬": {"clean_pass_held": True}}  # run_pass.py(예약 지점 먼저 지나가기)의 칸
PREWAIT = {"미리 안 섬": {"clean_no_prewait": True}, "글자 그대로": {"clean_no_prewait": True}}  # run_prewait.py의 칸
DOCK_S, DOCK_SPREAD = 3.0, 0.15  # 판정 장면: gz_v7의 dock.duration_s. 실물 W 도킹은 26.3 s(12-14 8단계, --dock-s 26). 도킹마다 ±15 %
LIMIT_S = 1500.0
STILL_MPS, STILL_RPS = 0.01, 0.05
# 선 까닭. 앞의 셋이 운반 로봇 때문이다
YIELD, HELD, HOME, GOING, DOCK, REST = "비켜 기다림", "예약 기다림", "집에서 기다림", "가는 중 섬", "도킹", "나머지"
BY_CARRIER = (YIELD, HELD, HOME)
WHYS = (*BY_CARRIER, GOING, DOCK, REST)
CODES = ("CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LINE_WAIT", "CLEAN_LINE_AHEAD", "CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED",
         "CLEAN_STUCK", "CLEAN_GAP")
LAP = re.compile(r"lap 1 in ([\d.]+) s: (\d+)/(\d+) lines")


def profile_params():
    """실물 프로필로 만든 관제 파라미터와 바꾼 키 목록."""
    from fleet_core.common.params import load_params
    kit = ROOT / "tools/real_pode/transport_cleaner"
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "fleet_params.yaml"
        keys = subprocess.run(
            ["bash", "-c", f'set -a; source "{kit}/real_1217.conf"; {SWITCHES}; set +a; source "{kit}/fleet_params.sh"; '
             f'make_params "{ROOT}/pc/fleet_core/fleet_core/data/fleet_params.yaml" "{out}" 2>/dev/null && echo "$PARAM_KEYS"'],
            check=True, capture_output=True, text=True).stdout.strip()
        return load_params(out), keys


def scenario():
    """계획기 주문 판과 같은 시나리오(gz_v7, 주문 8건)의 자리 · 주문 · 재고 · 팔 시간."""
    s = yaml.safe_load((ROOT / "sim/fleet_gz_sim/scenarios/gz_v7.yaml").read_text(encoding="utf-8"))
    stock = Counter()
    for arm in s["stock"].values():
        stock.update(arm)
    return {"robots": {n: r["start"] for n, r in s["robots"].items()}, "orders": s["orders"], "stock": dict(stock),
            "arm_s_per_item": s["arm"]["seconds_per_item"], "swap_step_s": s["arm"]["swap_seconds"] / 2}


def why_class(why: str) -> str:
    if not re.search(r"pode[12]", why):
        return REST  # 길을 못 이음, 주행 실패처럼 운반 로봇과 무관한 까닭
    return HELD if " is held by " in why or "cannot take" in why else YIELD


class Standing:
    """청소 로봇이 선 까닭. 관제 판단은 그대로 두고 함수의 답만 엿본다."""

    def __init__(self, w):
        self.w, self.t = w, w.traffic
        self.job, self.me = self.t._cleaners[CLEANER], self.t._robots[CLEANER]
        self.met, self.why, self.sum = False, "", Counter()
        self.texts = Counter()
        self.last, self.left = w.robots[CLEANER].pose, False
        self.yaw = w.robots[CLEANER].yaw
        t, watch, wait, defer = self.t, self.t._clean_watch_meeting, self.t._clean_wait, self.t._clean_defer

        def watched(m, job, now):
            self.met = watch(m, job, now)
            return self.met

        def waited(m, job, k, why, *a, **kw):
            self.why = why
            return wait(m, job, k, why, *a, **kw)

        def deferred(m, job, k, why):
            self.why = why
            return defer(m, job, k, why)

        t._clean_watch_meeting, t._clean_wait, t._clean_defer = watched, waited, deferred

    def reason(self, r) -> str:
        job, me = self.job, self.me
        if r.run is not None and r.run.kind == "dock":
            return DOCK
        if job.goal_id is not None or me.goal is not None:
            return GOING
        if job.stage == "home" or job.stage == "out":
            return HOME  # 피난(CLEAN_HOME) 뒤 집에서 쉬거나 다시 나갈 길이 비기를 기다림
        if self.met:
            return YIELD
        if job.wait_line is not None or (not job.queue and job.waiting):
            return why_class(self.why)
        if job.homing or job.stage == "back":
            return HELD  # 집 길의 지점이 비기를 기다림
        return REST

    def step(self):
        r, dt = self.w.robots[CLEANER], self.w.dt
        moved, turned = math.dist(self.last, r.pose), abs(math.remainder(r.yaw - self.yaw, math.tau))
        self.last, self.yaw = r.pose, r.yaw
        self.left = self.left or moved > 0
        if self.left and moved < STILL_MPS * dt and turned < STILL_RPS * dt:
            why = self.reason(r)
            self.sum[why] += dt
            if why in (YIELD, HELD):
                self.texts[f"{why}: " + re.sub(r"pode\d", "운반", "비켜 준 뒤" if self.met else self.why)] += dt


def run(cell: str, seed: int, params, scene: dict, dock_s: float, probe=None) -> dict:
    """probe(w): 걸음마다 step()을 부르고 끝에 result()(dict)를 기록에 더할 것."""
    import clean_share_sweep as cs
    from fake_robots.world.world import ZoneWorld
    from fleet_core.coverage import covered_by

    began = time.monotonic()
    w = ZoneWorld(layout="v7", seed=seed, params=params, overrides=dict({**CELLS, **EXTRA, **PASS, **PREWAIT}[cell]), robots=dict(scene["robots"]),
                  cleaners=(CLEANER,), rng_per_robot=True, orders=[dict(o) for o in scene["orders"]],
                  stock=dict(scene["stock"]), arm_s_per_item=scene["arm_s_per_item"],
                  swap_step_s=scene["swap_step_s"], dock_s=dock_s)
    # 도킹 시간 흔들림: 로봇의 몇 번째 도킹인지로만 정해 칸끼리 같다
    nth, dock_run = Counter(), w._dock_run

    def varied(r, cmd):
        nth[r.name] += 1
        w.dock_s = dock_s * random.Random(f"{seed}-{r.name}-{nth[r.name]}").uniform(1 - DOCK_SPREAD, 1 + DOCK_SPREAD)
        return dock_run(r, cmd)

    w._dock_run = varied
    x0, y0, x1, y1 = w.site.bounds()
    res = 0.025  # 물체 없는 비용 지도(clean_avoid가 켜져 있어 1 s마다 넣는다)
    empty = (res, x0 - 0.05, y0 - 0.05, math.ceil((x1 - x0 + 0.1) / res), math.ceil((y1 - y0 + 0.1) / res), [])
    job, got, stand = w.traffic._cleaners[CLEANER], w.traffic._robots[CLEANER], Standing(w)
    more = probe(w) if probe else None
    at = {o["id"]: o["at_s"] for o in scene["orders"]}
    feed, orders_end, lap, order_s, seen = 0.0, None, None, {}, 0
    min_centre, min_body, touch, trails, trail = math.inf, math.inf, 0, [], []
    while w.t < LIMIT_S and (orders_end is None or lap is None):
        if w.t >= feed:
            w.manager.on_costmap(CLEANER, *empty)
            feed = w.t + 1.0
        w.step()
        if more:
            more.step()
        for rep in w.central.reports[len(order_s):]:
            order_s[rep.order_id] = (round(w.t - at[rep.order_id], 1), rep.status)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if lap is None:
            stand.step()
            if more and hasattr(more, "standing"):
                more.standing(stand)
            # 덮은 비율: 첫 바퀴 줄 · 돌아가기 다리에서 관제가 받은 위치(tools/cleaner_defer_sweep.py와 같은 셈)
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
    plan = w.traffic._clean_plan
    hit = covered_by(plan.grid, plan.params, trails) if trails else None
    m = LAP.match(lap or "")
    codes = Counter(e.code for _, e in w.events if e.robot == CLEANER)
    limit = {i: (LIMIT_S - at[i], "못 끝냄") for i in at if i not in order_s}
    return {"cell": cell, "seed": seed, "dock_s": dock_s, "t_end": w.t, "wall_s": round(time.monotonic() - began, 1),
            "orders_end": orders_end, "shipped": sum(s == "SHIPPED" for _, s in order_s.values()),
            "orders": len(at), "order_s": {**order_s, **limit}, "lap_s": float(m[1]) if m else None,
            "lines": f"{m[2]}/{m[3]}" if m else f"{len(job.done)}/{len(job.segs)}",
            "covered": round(float((hit & plan.free).sum() / plan.free.sum()), 4) if hit is not None else 0.0,
            "stand_s": {k: round(stand.sum[k], 1) for k in WHYS},
            "stand_why": {k: round(v, 1) for k, v in stand.texts.most_common(12)},
            "codes": {c: codes[c] for c in CODES},
            "violations": [f"{v.code} {v.robot} {v.t:.1f} {v.detail}" for v in w.violations],
            "guard_stops": w.guard_stops, "touch_steps": touch, "min_centre": round(min_centre, 4),
            "min_body": round(min_body, 4) if math.isfinite(min_body) else None,
            "isolated": [e.detail for _, e in w.events if e.code == "ROBOT_ISOLATED"],
            "events": [[round(t, 1), e.robot, e.code, e.detail] for t, e in w.events if e.code != "ASSIGNMENTS"],
            **(more.result() if more else {})}


# ---- 표와 판정(기준: README.md) ----
def by_carrier(r):
    return sum(r["stand_s"][k] for k in BY_CARRIER)


def lap_s(r):
    return LIMIT_S if r["lap_s"] is None else r["lap_s"]


def rate(r):
    return r["shipped"] / ((r["orders_end"] or LIMIT_S) / 60.0)


def order_mean(r):
    return st.mean(s for s, _ in r["order_s"].values())


def paired(on, off, f):
    d = [f(a) - f(b) for a, b in zip(on, off, strict=True)]
    return st.mean(d), (st.stdev(d) / math.sqrt(len(d)) if len(d) > 1 else math.nan)


def judge(on, off):
    wait, lap, cover = (paired(on, off, f) for f in (by_carrier, lap_s, lambda r: r["covered"]))
    new = {v.split()[0] for r in on for v in r["violations"]} - {v.split()[0] for r in off for v in r["violations"]}
    touch, isolated = (sum(r["guard_stops"] + r["touch_steps"] for r in on), sum(len(r["isolated"]) for r in on))
    thr, tim = (st.mean(map(f, on)) / st.mean(map(f, off)) - 1 for f in (rate, order_mean))
    better = [m < -2 * e for m, e in (wait, lap)]
    return [(f"개선: 운반 때문에 선 시간 {wait[0]:+.1f} ± {wait[1]:.1f} s, 바퀴 {lap[0]:+.1f} ± {lap[1]:.1f} s 가운데 하나가 2SE 넘게 줄어듦",
             any(better)),
            (f"손해 없음: 주문 처리량 {thr:+.1%}(-20 % 안), 주문 시간 {tim:+.1%}(+20 % 안), "
             f"덮은 비율 {cover[0]:+.4f} ± {cover[1]:.4f}(2SE 넘게 줄지 않음)",
             thr >= -0.20 and tim <= 0.20 and cover[0] >= -2 * cover[1]),
            (f"안전: 접촉 {touch}, 새 위반 종류 {sorted(new) or 0}, 격리 {isolated}", not touch and not new and not isolated)]


def stopped(runs, cell) -> str:
    """같은 실패가 두 판이면 그 까닭. 끔 칸은 견줄 바탕이라 멈추지 않는다."""
    kinds = {"접촉": lambda r: r["guard_stops"] + r["touch_steps"], "격리": lambda r: r["isolated"],
             "주문 못 끝냄": lambda r: r["orders_end"] is None, "바퀴 못 끝냄": lambda r: r["lap_s"] is None}
    mine = [r for r in runs if r["cell"] == cell and cell != OFF]
    return next((k for k, f in kinds.items() if sum(bool(f(r)) for r in mine) >= 2), "")


def report(runs, verdict: bool) -> str:
    seeds = sorted({r["seed"] for r in runs if r["cell"] == OFF})
    by = {(r["cell"], r["seed"]): r for r in runs}
    cells = [c for c in (*CELLS, *EXTRA) if all((c, s) in by for s in seeds)]
    q = {c: [by[c, s] for s in seeds] for c in cells}
    rows = [f"seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}판), 도킹 {runs[0]['dock_s']:g} s ±{DOCK_SPREAD:.0%}", "",
            "| 잰 것(판마다 평균) | " + " | ".join(cells) + " |", "|" + "---|" * (len(cells) + 1)]
    means = [("운반 로봇 때문에 선 시간(s)", by_carrier, 1), *((f"· {k}(s)", lambda r, k=k: r["stand_s"][k], 1) for k in BY_CARRIER),
             *((f"그 밖: {k}(s)", lambda r, k=k: r["stand_s"][k], 1) for k in (GOING, DOCK, REST)),
             ("바퀴 시간(s)", lap_s, 1), ("덮은 비율", lambda r: r["covered"], 4), ("주문/분", rate, 4),
             ("주문 시간(s)", order_mean, 1), ("주문 다 끝난 때(s)", lambda r: r["orders_end"] or LIMIT_S, 1)]
    for name, f, n in means:
        rows.append(f"| {name} | " + " | ".join(f"{st.mean(map(f, q[c])):.{n}f}" for c in cells) + " |")
    rows += ["", "| 센 것(모든 판의 합) | " + " | ".join(cells) + " |", "|" + "---|" * (len(cells) + 1)]
    counts = [("비키기(CLEAN_YIELD)", lambda r: r["codes"]["CLEAN_YIELD"]), ("집으로 감(CLEAN_HOME)", lambda r: r["codes"]["CLEAN_HOME"]),
              ("줄 앞 기다림(CLEAN_LINE_WAIT)", lambda r: r["codes"]["CLEAN_LINE_WAIT"]),
              ("다른 줄 먼저(CLEAN_LINE_AHEAD)", lambda r: r["codes"]["CLEAN_LINE_AHEAD"]),
              ("줄 미룸 · 넘김", lambda r: r["codes"]["CLEAN_LINE_DEFERRED"] + r["codes"]["CLEAN_LINE_SKIPPED"]),
              ("CLEAN_STUCK", lambda r: r["codes"]["CLEAN_STUCK"]), ("위반", lambda r: len(r["violations"])),
              ("몸 닿기 직전 멈춤", lambda r: r["guard_stops"]), ("몸이 겹친 걸음", lambda r: r["touch_steps"]),
              ("격리", lambda r: len(r["isolated"])), ("주문 못 끝낸 판", lambda r: r["orders_end"] is None),
              ("바퀴 못 끝낸 판", lambda r: r["lap_s"] is None)]
    for name, f in counts:
        rows.append(f"| {name} | " + " | ".join(str(sum(map(f, q[c]))) for c in cells) + " |")
    rows.append("| 최소 중심 / 몸 거리(m) | " + " | ".join(
        f"{min(r['min_centre'] for r in q[c]):.3f} / {min((r['min_body'] for r in q[c] if r['min_body'] is not None), default=math.nan):.3f}"
        for c in cells) + " |")
    rows += ["", "짝지은 차이(칸 − 끔, 평균 ± 표준오차):", "", "| 잰 것 | " + " | ".join(cells[1:]) + " |", "|" + "---|" * len(cells)]
    for name, f, n in (*means, ("비키기(회/판)", counts[0][1], 1), ("집으로 감(회/판)", counts[1][1], 2)):
        out = [paired(q[c], q[OFF], f) for c in cells[1:]]
        rows.append(f"| {name} | " + " | ".join(f"{m:+.{n}f} ± {e:.{n}f}" for m, e in out) + " |")
    passed = []
    for c in cells[1:] if verdict else ():
        checks = judge(q[c], q[OFF])
        rows += ["", f"**{c}: {'통과' if all(ok for _, ok in checks) else '미달'}**", "",
                 *(f"- {name}: {'통과' if ok else '미달'}" for name, ok in checks)]
        if all(ok for _, ok in checks):
            passed.append((paired(q[c], q[OFF], by_carrier)[0], c))
    rows += [f"\n**{c}: 같은 실패 두 번({stopped(runs, c)})으로 멈춤, 미달**" for c in (*CELLS, *EXTRA) if stopped(runs, c)]
    rows += ["", f"실물 판 후보: {min(passed)[1] if passed else '없음'}(통과한 칸 가운데 운반 로봇 때문에 선 시간이 가장 많이 준 칸)"
             if verdict else "판정에 쓰지 않는 기록이다."]
    for c in cells:
        why = Counter()
        for r in q[c]:
            why.update(r["stand_why"])
        rows += ["", f"{c} 선 까닭(판마다 평균 s): " + ", ".join(f"{k} {v / len(seeds):.1f}" for k, v in why.most_common(8))]
        rows += [f"- 위반(seed {r['seed']}): {v}" for r in q[c] for v in r["violations"]]
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="301-310")
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=[*CELLS, *EXTRA])
    ap.add_argument("--dock-s", type=float, default=DOCK_S)
    ap.add_argument("--out", default="decide")
    ap.add_argument("--report", help="이 이름의 jsonl로 표만 만든다")
    args = ap.parse_args()
    log = HERE / f"{args.report or args.out}.jsonl"
    runs = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if not args.report:
        params, keys = profile_params()
        print("profile:", keys, flush=True)
        lo, _, hi = args.seeds.partition("-")
        scene, have = scenario(), {(r["cell"], r["seed"], r["dock_s"]) for r in runs}
        for seed in range(int(lo), int(hi or lo) + 1):
            for cell in args.cells:
                if (cell, seed, args.dock_s) in have or stopped(runs, cell):
                    continue
                r = run(cell, seed, params, scene, args.dock_s)
                runs.append(r)
                with log.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(r, ensure_ascii=False) + "\n")
                print(f"{cell} seed {seed}: 선 시간 {by_carrier(r):.1f} {r['stand_s']}, 바퀴 {r['lap_s']}, 덮음 {r['covered']}, "
                      f"주문 {r['shipped']}/{r['orders']} {r['orders_end']}, 위반 {len(r['violations'])}, 직전 멈춤 {r['guard_stops']}, "
                      f"벽시계 {r['wall_s']} s", flush=True)
    if {r["cell"] for r in runs} >= {OFF}:
        text = report(runs, log.stem == "decide")
        log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
        print(text)


if __name__ == "__main__":
    main()
