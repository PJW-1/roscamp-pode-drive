"""결과를 본 뒤 더한 검사: CLEAN_HOME(비킬 자리 없음) 때 비킬 점 후보 수와, 후보 시도 상한(YIELD_TRIES 40)을
없앴다면 비킬 다리가 있었는지. 레포 뿌리에서:

    python3 results/2026-12-03/cleaner_d2_stuck/extra_tries.py --jobs 4 > results/2026-12-03/cleaner_d2_stuck/extra_tries.md

판은 stuck_events.py와 같다(같은 seed · 조건이면 같은 판). 검사는 쥐지 않는 순수 함수만 부른다.
"""
import argparse
import math
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stuck_events as se  # noqa: E402
from stuck_events import sw  # noqa: E402


class TriesTrace(se.EventTrace):
    def yield_check(self, other):
        import fleet_core.traffic.zone.cleaning as cl
        tr = self.w.traffic
        m = tr._robots[sw.CLEANER]
        p = tr.params

        def one():
            band = tr._clean_band(other, full=True) or [(other.x, other.y)]
            reach = tr._band_reach()
            spots = [(float(tr._clean_plan.grid.xs[i]), float(tr._clean_plan.grid.ys[j]))
                     for j, i in zip(*tr._clean_plan.free.nonzero())]
            outside = sum(cl._path_gap(q, band) > reach + p.clean_yield_margin_m for q in spots)
            limit = cl.YIELD_TRIES
            try:
                cl.YIELD_TRIES = 10 ** 9
                free = tr._clean_yield_leg(m, other)
            finally:
                cl.YIELD_TRIES = limit
            return {"spots_outside": outside, "spots_all": len(spots),
                    "yield_40": tr._clean_yield_leg(m, other) is not None,
                    "yield_unlimited": free is not None,
                    "unlimited_len": (round(sum(math.dist(a, b) for a, b in zip(free.points, free.points[1:])), 3)
                                      if free is not None else None)}
        return self.flipped(one)


def one_run(task):
    cond, seed = task
    sw.Trace = TriesTrace
    name = next(c for c in sw.CONDITIONS if c[0] == "d2_default")
    run = sw.run_one(name[0], name[1], name[2], {**name[3], "clean_band_from_plan": se.CONDITIONS[cond]},
                     seed, None, True)
    return cond, seed, run["trace"]["homes"], run["clean_yield_events"]["CLEAN_STUCK"]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=se.seeds_arg, default=se.seeds_arg("1-120"))
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    tasks = [(c, s) for c in ("off", "on") for s in a.seeds]
    homes = {"off": [], "on": []}
    stuck = Counter()
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        for cond, seed, hs, n in pool.map(one_run, tasks):
            homes[cond] += [{"seed": seed, **h} for h in hs]
            stuck[cond] += n
    print("| 조건 | STUCK(같은 판인지 확인) | CLEAN_HOME | 그 띠, 상한 40 | 그 띠, 상한 없음 | 곧은 선, 상한 없음 | "
          "띠 밖 후보 0개 | 띠 밖 후보 가운데 값 |")
    print("|---|---|---|---|---|---|---|---|")
    for c, flag in (("off", "straight"), ("on", "plan")):
        hs = [h for h in homes[c] if h.get("yield_cf")]
        own = [h["yield_cf"][flag] for h in hs]
        st = [h["yield_cf"]["straight"] for h in hs]
        outs = sorted(x["spots_outside"] for x in own)
        print(f"| {c} | {stuck[c]} | {len(hs)} | {sum(x['yield_40'] for x in own)} | "
              f"{sum(x['yield_unlimited'] for x in own)} | {sum(x['yield_unlimited'] for x in st)} | "
              f"{sum(o == 0 for o in outs)} | {outs[len(outs) // 2] if outs else '-'} |")
    print()
    for c, flag in (("off", "straight"), ("on", "plan")):
        lens = sorted(h["yield_cf"][flag]["unlimited_len"] for h in homes[c]
                      if h.get("yield_cf") and h["yield_cf"][flag]["yield_unlimited"])
        if lens:
            print(f"- {c}: 상한 없이 찾은 비킬 다리 길이 m: 가운데 값 {lens[len(lens) // 2]}, 최대 {lens[-1]}, {len(lens)}개")
    return 0


if __name__ == "__main__":
    sys.exit(main())
