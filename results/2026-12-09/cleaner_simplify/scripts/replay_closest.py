"""헤드리스 판 하나를 다시 돌려 청소 로봇과 운반 로봇이 가장 가까워진 순간과 그 앞뒤 사건을 찍는다.

    python3 results/2026-12-09/cleaner_simplify/scripts/replay_closest.py v7 3 clean_keep_line=true
저장소 뿌리에서 PYTHONPATH=pc/fleet_core:sim/fake_robots:tools 로 돈다(cleaner_defer_sweep와 같은 세계).
"""
from __future__ import annotations

import math
import sys

import yaml

import cleaner_defer_sweep as S
from fake_robots.world.world import ZoneWorld


def main(argv) -> int:
    layout, seed = argv[0], int(argv[1])
    extra = {k: yaml.safe_load(v) for k, v in (a.split("=", 1) for a in argv[2:])}
    robots = dict(S.TRANSPORTS)
    robots[S.CLEANER] = "P-1"
    w = ZoneWorld(layout=layout, seed=seed, robots=robots, overrides=extra, cleaners=(S.CLEANER,))
    best = (math.inf, None, None, None, None)
    # 끝 조건 · 거리 셈은 cleaner_defer_sweep.run_one과 같게 둔다
    last_event, orders_end, lap_done, seen = 0.0, None, False, 0
    while w.t < S.LIMIT_S:
        n_events = len(w.events)
        w.step()
        if len(w.events) > n_events:
            last_event = w.t
        elif w.t - last_event > S.STALL_S:
            break
        if orders_end is None and w.orders_done():
            orders_end = w.t
        if not lap_done:
            lap_done = any(e.code == "CLEAN_LAP_DONE" for _, e in w.events[seen:])
            seen = len(w.events)
        c = w.robots[S.CLEANER]
        for n in S.TRANSPORTS:
            r = w.robots[n]
            if r.removed:
                continue
            d = math.dist((c.x, c.y), (r.x, r.y))
            if d < best[0]:
                best = (d, w.t, n, (round(c.x, 3), round(c.y, 3)), (round(r.x, 3), round(r.y, 3)))
        if orders_end is not None and lap_done:
            break
    d, t0, n, here, there = best
    print(f"closest {d:.4f} m at {t0:.1f} s: {S.CLEANER} {here}, {n} {there}")
    for t, e in w.events:
        if e.robot == S.CLEANER and e.code != "CLEAN_SENT" and abs(t - t0) < 40:
            print(f"{t:7.1f} {e.code} {e.robot}: {e.detail}")
        elif e.robot == n and abs(t - t0) < 8:
            print(f"{t:7.1f} {e.code} {e.robot}: {e.detail}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
