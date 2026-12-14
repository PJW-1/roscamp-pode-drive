"""판정 뒤 진단: 운반 로봇이 청소 로봇 때문에 선 시간을 걸음마다 잰다.

- 노드 기다림: 운반 로봇이 기다리는 노드를 청소 로봇이 쥐고 있다.
- 가까이 멈춤: 운반 로봇이 주행 중 막힘(blocked)이고 청소 로봇이 0.6 m 안에 있다.

    python3 block_time.py CELL SEED...   (CELL = off | only1 | placebo)
"""
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import cleaner_defer_sweep as S  # noqa: E402
from fake_robots.world.world import ZoneWorld  # noqa: E402

CELLS = {"off": {"clean_route_legs": True},
         "only1": {"clean_route_legs": True, "clean_wait_near_m": 0.5},
         "placebo": {"clean_route_legs": True, "clean_wait_check_s": 1.1}}


def one(args):
    cell, seed = args
    w = ZoneWorld(layout="v7", seed=seed, robots={**S.TRANSPORTS, S.CLEANER: "P-1"},
                  overrides=CELLS[cell], cleaners=(S.CLEANER,))
    node_wait = {n: 0.0 for n in S.TRANSPORTS}
    near_stop = {n: 0.0 for n in S.TRANSPORTS}
    prev = w.t
    while w.t < S.LIMIT_S and not w.orders_done():
        w.step()
        dt, prev = w.t - prev, w.t
        g = w.grants()
        held = set(g.nodes_of(S.CLEANER))
        waiting = g.waiting()
        c = w.robots[S.CLEANER]
        for n in S.TRANSPORTS:
            r = w.robots[n]
            if held & set(waiting.get(n, ())):
                node_wait[n] += dt
            elif r.run is not None and getattr(r.run, "blocked", False) and math.dist((r.x, r.y), (c.x, c.y)) < 0.6:
                near_stop[n] += dt
    return {"cell": cell, "seed": seed, "end": round(w.t, 1),
            "node_wait": round(sum(node_wait.values()), 1), "near_stop": round(sum(near_stop.values()), 1)}


if __name__ == "__main__":
    cells = sys.argv[1].split(",")
    seeds = [int(s) for s in sys.argv[2:]]
    with ProcessPoolExecutor(4) as ex:
        for res in ex.map(one, [(c, s) for c in cells for s in seeds]):
            print(json.dumps(res), flush=True)
