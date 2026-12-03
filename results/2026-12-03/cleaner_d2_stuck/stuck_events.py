"""d2 청소 STUCK 사건 기록(헤드리스). 레포 뿌리에서:

    python3 results/2026-12-03/cleaner_d2_stuck/stuck_events.py --seeds 1-120 --jobs 4 \
        --out results/2026-12-03/cleaner_d2_stuck/runs

판 하나는 tools/cleaner_defer_sweep.py의 run_one(d2_default, --trace)과 같다. 거기에 더해
- 청소 로봇의 CLEAN_HOME · CLEAN_STUCK마다 띠 반사실(같은 tick에 clean_band_from_plan만 뒤집어
  비킬 다리 · 집 다리를 다시 만든다. 쥐지 않는 순수 검사만 쓴다)을 적고,
- 판의 모든 사건(시각, 로봇, 코드, 내용)을 runs/events/<조건>_<seed>.json.gz에 남긴다.
분류는 classify.py가 한다(보고서 2절의 기준).
"""
import argparse
import gzip
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for sub in ("tools", "pc/fleet_core", "sim/fake_robots"):
    if str(REPO / sub) not in sys.path:
        sys.path.insert(0, str(REPO / sub))
import cleaner_defer_sweep as sw  # noqa: E402

CONDITIONS = {"off": False, "on": True}


def band_len(band) -> float:
    return sum(math.dist(a, b) for a, b in zip(band, band[1:])) if band else 0.0


class EventTrace(sw.Trace):
    """sw.Trace에 CLEAN_HOME · CLEAN_STUCK 때의 띠 반사실과 전체 사건을 더한다."""

    def __init__(self, w, transports, cleaning):
        super().__init__(w, transports, cleaning)
        self.mine = 0
        self.homes, self.stucks = [], []

    def flipped(self, fn):
        """clean_band_from_plan을 끔 · 켬으로 두고 fn()을 부른 값(원래 값으로 되돌린다)."""
        p = self.w.traffic.params
        was = p.clean_band_from_plan
        out = {}
        try:
            for name, flag in (("straight", False), ("plan", True)):
                object.__setattr__(p, "clean_band_from_plan", flag)
                out[name] = fn()
        finally:
            object.__setattr__(p, "clean_band_from_plan", was)
        return out

    def yield_check(self, other):
        tr = self.w.traffic
        m = tr._robots[sw.CLEANER]

        def one():
            band = tr._clean_band(other, full=True)
            return {"band_pts": len(band or ()), "band_len": round(band_len(band), 3),
                    "backup": tr._clean_backup_leg(m, other) is not None,
                    "yield": tr._clean_yield_leg(m, other) is not None}
        return self.flipped(one)

    def home_check(self):
        tr = self.w.traffic
        m, job = tr._robots[sw.CLEANER], tr._cleaners[sw.CLEANER]
        leaving = job.escape_from

        def one():
            leg = tr._back_leg(m, job, leaving)
            if leg is None:
                return {"why": "no leg"}
            why = tr._clean_conflict(m, leg, leaving)
            if not why:
                blockers = tr.grants.blockers(sw.CLEANER, [tr._clean_plan.floor], list(leg.nodes), None)
                if blockers:
                    who = sorted({h for hs in blockers.values() for h in hs})
                    why = f"cannot take {sorted(blockers)} from {', '.join(who)}"
            return {"why": why, "nodes": list(leg.nodes)}
        return self.flipped(one)

    def step(self) -> None:
        w, tr = self.w, self.w.traffic
        for t, e in w.events[self.mine:]:
            if e.robot != sw.CLEANER or e.code not in ("CLEAN_HOME", "CLEAN_STUCK"):
                continue
            job = tr._cleaners[sw.CLEANER]
            rec = {"t": round(t, 2), "detail": e.detail, "snap": self.snapshot(job)}
            if e.code == "CLEAN_HOME":
                name = sw.NAMED.search(e.detail)
                other = tr._robots.get(name[0]) if name else None
                rec["yield_cf"] = self.yield_check(other) if other is not None else None
                self.homes.append(rec)
            else:
                rec["home_cf"] = self.home_check()
                rec["escape_from"] = job.escape_from
                self.stucks.append(rec)
        self.mine = len(w.events)
        super().step()

    def result(self) -> dict:
        out = super().result()
        out["homes"], out["stucks"] = self.homes, self.stucks
        out["all_events"] = [(round(t, 2), e.robot, e.code, e.detail) for t, e in self.w.events]
        return out


def one_run(task):
    cond, seed, out_dir = task
    sw.Trace = EventTrace
    name = next(c for c in sw.CONDITIONS if c[0] == "d2_default")
    run = sw.run_one(name[0], name[1], name[2], {**name[3], "clean_band_from_plan": CONDITIONS[cond]},
                     seed, None, True)
    events = run["trace"].pop("all_events")
    path = Path(out_dir) / "events" / f"{cond}_{seed}.json.gz"
    with gzip.open(path, "wt", encoding="utf-8") as f:
        json.dump(events, f, ensure_ascii=False)
    run["cond"] = cond
    return run


def seeds_arg(text: str) -> list[int]:
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=seeds_arg, default=seeds_arg("1-120"))
    ap.add_argument("--conds", nargs="+", default=list(CONDITIONS), choices=list(CONDITIONS))
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    (a.out / "events").mkdir(parents=True, exist_ok=True)
    tasks = [(c, s, str(a.out)) for c in a.conds for s in a.seeds]
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        for run in pool.map(one_run, tasks):
            path = a.out / f"{run['cond']}_{run['seed']}.json"
            path.write_text(json.dumps(run, ensure_ascii=False))
            ev = run["clean_yield_events"]
            print(f"{run['cond']} seed {run['seed']}: STUCK {ev['CLEAN_STUCK']} HOME {ev['CLEAN_HOME']} "
                  f"t_end {run['t_end']:.0f} stalled {run['stalled_at']}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
