"""헤드리스 판 하나를 cleaner_defer_sweep과 같은 틀로 돌려, 청소 로봇과 운반 로봇이 가장 가까웠던 때와 그 앞뒤 사건을 찍는다.

    python3 min_gap_trace.py SEED [KEY=VALUE ...]
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import cleaner_defer_sweep as S  # noqa: E402
from fake_robots.world.world import ZoneWorld  # noqa: E402


def main(seed: int, sets: list[str]) -> None:
    extra = {k: yaml.safe_load(v) for k, v in (s.split("=", 1) for s in sets)}
    robots = {**S.TRANSPORTS, S.CLEANER: "P-1"}
    w = ZoneWorld(layout="v7", seed=seed, robots=robots, overrides=extra, cleaners=(S.CLEANER,))
    best, at, poses = math.inf, None, None
    orders_end, lap_done = None, False
    while w.t < S.LIMIT_S:
        w.step()
        c = w.robots[S.CLEANER]
        for n in S.TRANSPORTS:
            r = w.robots[n]
            if not r.removed and math.dist((c.x, c.y), (r.x, r.y)) < best:
                best, at = math.dist((c.x, c.y), (r.x, r.y)), w.t
                job = w.traffic._cleaners[S.CLEANER]
                poses = (n, (round(c.x, 3), round(c.y, 3)), (round(r.x, 3), round(r.y, 3)),
                         w.traffic._robots[n].phase, job.leg.kind if job.leg else None,
                         job.leg.target if job.leg else None)
        if orders_end is None and w.orders_done():
            orders_end = w.t
        lap_done = lap_done or any(e.code == "CLEAN_LAP_DONE" for _, e in w.events)
        if orders_end is not None and lap_done:
            break
    print(f"seed {seed} {extra}: 최소 거리 {best:.4f} m @ {at:.1f} s, {poses}")
    for t, e in w.events:
        if at - 12 <= t <= at + 3 and (e.robot == S.CLEANER or e.robot == poses[0]):
            print(f"  {t:6.1f} {e.robot} {e.code} {e.detail[:130]}")


if __name__ == "__main__":
    main(int(sys.argv[1]), sys.argv[2:])
