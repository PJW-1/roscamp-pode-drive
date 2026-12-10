"""머리 없는 세계의 남은 거리 예측 오차: 0.5 s마다 관제의 leg_left를 부르고 가짜 로봇의 참 자리로 달린 거리를 잰다.

    python3 headless_eta.py -c default no_cleaner --seeds 1 2 --json out.json [--set KEY=VALUE]

판 설정은 tools/cleaner_defer_sweep.py의 조건을 그대로 쓰고, 운반 주문이 모두 끝나면 멈춘다(상한 900 s,
90 s 동안 사건이 없으면 멈춤도 같다). leg_left는 읽기만 하므로 판의 진행은 sweep와 같다.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
for sub in ("pc/fleet_core", "sim/fake_robots", "tools"):
    sys.path.insert(0, str(REPO / sub))
sys.path.insert(0, str(HERE))

import cleaner_defer_sweep as sweep  # noqa: E402
from eta_err import SEG_DONE, Track  # noqa: E402
from gz_eta import leg_sample  # noqa: E402
from record_legs import finish  # noqa: E402

EVERY_S = 0.5


def run(name, seed, more):
    from fake_robots.world.world import ZoneWorld
    _, layout, kind, extra = next(c for c in sweep.CONDITIONS if c[0] == name)
    robots = dict(sweep.TRANSPORTS)
    if kind != sweep.NO_CLEANER:
        robots[sweep.CLEANER] = "P-1"
    w = ZoneWorld(layout=layout, seed=seed, robots=robots, overrides={**extra, **more},
                  cleaners=() if kind == sweep.NO_CLEANER else (sweep.CLEANER,))
    tag = f"{name}/{seed}"
    poses = {n: [] for n in sweep.TRANSPORTS}
    samples, last, last_event = [], -1e9, 0.0
    while w.t < sweep.LIMIT_S:
        n_events = len(w.events)
        w.step()
        for n in poses:
            r = w.robots[n]
            poses[n].append((w.t, r.x, r.y))
        if len(w.events) > n_events:
            last_event = w.t
        elif w.t - last_event > sweep.STALL_S:
            break
        if w.t - last >= EVERY_S - 1e-9:
            last = w.t
            samples += [leg_sample(leg, tag, w.t) for leg in w.traffic.leg_left()]
        if w.orders_done():
            break
    ends, end_of = {}, {}
    for t, e in w.events:
        m = SEG_DONE.match(e.detail) if e.code == "SEGMENT_DONE" else None
        if m:
            ends.setdefault((m[1], int(m[2])), t)
            if m[4] in w.site.nodes:
                end_of.setdefault((m[1], int(m[2])), w.site.node_pose(m[4])[:2])
    return finish(samples, ends, {n: Track(v) for n, v in poses.items()}, end_of)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--conditions", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, required=True)
    ap.add_argument("--set", action="append", default=[], dest="sets", metavar="KEY=VALUE")
    ap.add_argument("--json", type=Path, required=True)
    args = ap.parse_args()
    import yaml
    more = {k: yaml.safe_load(v) for k, v in (p.split("=", 1) for p in args.sets)}
    out = []
    for name in args.conditions:
        for seed in args.seeds:
            got = run(name, seed, more)
            print(name, seed, len(got), flush=True)
            out += got
    args.json.write_text(json.dumps({"overrides": more, "samples": out}, ensure_ascii=False),
                         encoding="utf-8")


if __name__ == "__main__":
    main()
