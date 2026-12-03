"""결과를 본 뒤 더한 검사: CLEAN_HOME(비킬 자리 없음) 때 비킬 점 후보가 어느 검사에서 버려졌는지 센다.
레포 뿌리에서:

    python3 results/2026-12-03/cleaner_d2_stuck/extra_reject.py --jobs 4 > results/2026-12-03/cleaner_d2_stuck/extra_reject.md

_clean_yield_leg(cleaning.py)의 검사를 같은 차례로 옮겨, 후보마다 처음 걸린 검사를 센다(시도 상한 없음).
옮긴 함수가 원래 함수(상한 없음)와 같은 답(다리 있음 · 없음)을 내는지 사건마다 확인한다.
"""
import argparse
import math
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stuck_events as se  # noqa: E402
from stuck_events import sw  # noqa: E402

ORDER = ["band", "near_other_robot", "beside_unheld_node", "no_astar", "not_clear", "crosses_ahead",
         "passes_near_transport", "passes_near_other", "not_shared", "held_node", "ok"]


def reasons(tr, m, other):
    import fleet_core.traffic.zone.cleaning as cl
    from fleet_core.fleet_map import SHARED
    from fleet_core.fleet_map.geometry import point_segment_distance, segments_cross
    plan, p, site = tr._clean_plan, tr.params, tr.site
    here, pos = (m.x, m.y), (other.x, other.y)
    band = tr._clean_band(other, full=True) or [pos]
    way = tr._clean_way(other, full=True)
    first = way[1] if way is not None and way[0] == band else 1
    reach = tr._band_reach()
    ahead = tr._band_ahead(band) if first == 1 else tr._band_ahead(band, first)
    steps = plan.steps(here)
    js, iz = plan.free.nonzero()
    ranked = sorted((float(steps[j, i]), math.dist(here, q), q) for j, i in zip(js, iz)
                    if math.isfinite(steps[j, i])
                    for q in [(float(plan.grid.xs[i]), float(plan.grid.ys[j]))])
    rest = [o for o in tr._robots.values() if o is not m and o is not other and o.placed]
    body, start_gap = 2 * p.footprint_radius_m, math.dist(here, pos)
    count, found = Counter(), False
    for _, _, spot in ranked:
        if cl._path_gap(spot, band) <= reach + p.clean_yield_margin_m:
            count["band"] += 1
            continue
        if any(math.dist(spot, (o.x, o.y)) <= p.clean_conflict_reach_m for o in rest):
            count["near_other_robot"] += 1
            continue
        if tr._beside_unheld_node(spot, reach):
            count["beside_unheld_node"] += 1
            continue
        try:
            sent, checked = plan.way(here, spot)
        except ValueError:
            count["no_astar"] += 1
            continue
        if len(sent) < 2 or not plan.clear(checked):
            count["not_clear"] += 1
            continue
        if len(ahead) >= 2 and any(segments_cross(a, b, c, d) for a, b in pairwise(sent)
                                   for c, d in pairwise(ahead)):
            count["crosses_ahead"] += 1
            continue
        if min(point_segment_distance(pos, a, b) for a, b in pairwise(sent)) < min(body, start_gap) - 1e-6:
            count["passes_near_transport"] += 1
            continue
        if any(cl._path_gap((o.x, o.y), sent) <= p.clean_conflict_reach_m for o in rest):
            count["passes_near_other"] += 1
            continue
        leg = tr._leg(cl.YIELD, "clean_yield", sent, None)
        if any(site.nodes[n].zone is None or site.zones[site.nodes[n].zone].kind != SHARED
               for n in leg.nodes):
            count["not_shared"] += 1
            continue
        held = [(n, tr.grants.node_holder(n)) for n in leg.nodes]
        if any(h not in ("", m.name) and (h != other.name or tr._near_its_node(h, n))
               and cl._path_gap(site.node_pose(n), sent) < math.dist(site.node_pose(n), here) - 1e-6
               for n, h in held):
            count["held_node"] += 1
            continue
        count["ok"] += 1
        found = True
        break
    _ = replace
    return count, found, len(ahead), round(sum(math.dist(a, b) for a, b in pairwise(ahead)), 3)


class RejectTrace(se.EventTrace):
    def yield_check(self, other):
        import fleet_core.traffic.zone.cleaning as cl
        tr = self.w.traffic
        m = tr._robots[sw.CLEANER]

        def one():
            count, found, n_ahead, ahead_len = reasons(tr, m, other)
            limit = cl.YIELD_TRIES
            try:
                cl.YIELD_TRIES = 10 ** 9
                real = tr._clean_yield_leg(m, other) is not None
            finally:
                cl.YIELD_TRIES = limit
            return {"count": dict(count), "found": found, "real": real, "ahead_pts": n_ahead,
                    "ahead_len": ahead_len}
        return self.flipped(one)


def one_run(task):
    cond, seed = task
    sw.Trace = RejectTrace
    name = next(c for c in sw.CONDITIONS if c[0] == "d2_default")
    run = sw.run_one(name[0], name[1], name[2], {**name[3], "clean_band_from_plan": se.CONDITIONS[cond]},
                     seed, None, True)
    return cond, seed, run["trace"]["homes"]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=se.seeds_arg, default=se.seeds_arg("1-120"))
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    homes = {"off": [], "on": []}
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        for cond, seed, hs in pool.map(one_run, [(c, s) for c in ("off", "on") for s in a.seeds]):
            homes[cond] += [h for h in hs if h.get("yield_cf")]
    print("후보마다 처음 걸린 검사(CLEAN_HOME 사건마다 셈을 더함, 시도 상한 없음)\n")
    head = ["조건 / 띠", "사건", "옮긴 함수 = 원래 함수", *ORDER, "ahead 길이 평균 m"]
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for c, flags in (("off", ("straight",)), ("on", ("plan", "straight"))):
        for flag in flags:
            xs = [h["yield_cf"][flag] for h in homes[c]]
            tot = Counter()
            for x in xs:
                tot.update(x["count"])
            same = sum(x["found"] == x["real"] for x in xs)
            al = sum(x["ahead_len"] for x in xs) / len(xs) if xs else 0
            print(f"| {c} / {flag} | {len(xs)} | {same}/{len(xs)} | " + " | ".join(str(tot[k]) for k in ORDER)
                  + f" | {al:.2f} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
