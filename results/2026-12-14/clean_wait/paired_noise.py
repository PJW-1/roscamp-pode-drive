"""판정 뒤 진단: 로봇마다 난수를 따로 쓰는 헤드리스 판.

기본 세계는 난수 하나를 네 대가 같이 써서, 청소 로봇 행동이 바뀌면 운반 로봇의 속도 흔들림도 통째로 바뀐다.
여기서는 걸음마다 그 로봇의 난수(seed-로봇 이름)를 쓰게 해서, 칸끼리 운반 로봇 흔들림을 맞춘다.
운반 로봇이 청소 로봇 때문에 선 시간도 잰다(노드 기다림 · 0.6 m 안에서 섬).

    python3 paired_noise.py CELL[,CELL...] SEED...   (CELL = off | only1 | only2 | both | placebo)
"""
import json
import math
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
import cleaner_defer_sweep as S  # noqa: E402
from fake_robots.world import world as W  # noqa: E402

BASE = {"clean_route_legs": True}
CELLS = {"off": BASE,
         "only1": {**BASE, "clean_wait_near_m": 0.5},
         "only2": {**BASE, "clean_skip_parked": True},
         "both": {**BASE, "clean_wait_near_m": 0.5, "clean_skip_parked": True},
         "placebo": {**BASE, "clean_wait_check_s": 1.1}}


class Paired(W.ZoneWorld):
    @property
    def rng(self):
        cur = self.__dict__.get("_cur")
        if cur is None:
            return self.__dict__["_base_rng"]
        rngs = self.__dict__.setdefault("_rngs", {})
        if cur not in rngs:
            rngs[cur] = random.Random(f"{self.seed}-{cur}")
        return rngs[cur]

    @rng.setter
    def rng(self, value):
        self.__dict__["_base_rng"] = value

    def _with(self, name, fn, *a):
        self.__dict__["_cur"] = name
        try:
            return fn(*a)
        finally:
            self.__dict__["_cur"] = None

    def _sample(self, r):
        return self._with(r.name, super()._sample, r)

    def _finished(self, name, result):
        return self._with(name, super()._finished, name, result)

    def _move(self):
        # world.py ZoneWorld._move와 같고, 로봇마다 그 로봇의 난수를 쓰게 _cur만 둔다
        for name, r in self.robots.items():
            run = r.run
            if r.removed or run is None:
                continue
            self.__dict__["_cur"] = name
            try:
                if isinstance(run, W.OrderRun) and W.stops_for_lost_contact(self.params, r, self.t):
                    result = run.done(False, W.HEARTBEAT_LOST)
                elif r.stuck and run.kind != W.DOCK:
                    run.stuck_s = getattr(run, "stuck_s", 0.0) + W.DT
                    if run.stuck_s >= W.STUCK_TIMEOUT_S - 1e-9:
                        r.run = None
                        self._finished(name, W.Result(run.kind, run.goal_id, False, "TIMEOUT"))
                    continue
                elif self.ladder is not None:
                    result = self.ladder.step(self, r, run)
                else:
                    result = run.step(self, r)
            finally:
                self.__dict__["_cur"] = None
            if result is not None:
                r.run = None
                if isinstance(run, W.OrderRun):
                    self._plan_report(name, run, ended=True)
                view = self.traffic.robot_view(name) if self.traffic is not None else {}
                self.order_metrics.run_ended(self.t, name, run, result, r, view)
                self._finished(name, result)
            elif isinstance(run, W.OrderRun):
                self._feedback(name, run)
                self._plan_report(name, run)


def one(args):
    cell, seed = args
    robots = {**S.TRANSPORTS, S.CLEANER: "P-1"} if cell != "none" else dict(S.TRANSPORTS)
    w = Paired(layout="v7", seed=seed, robots=robots, overrides=CELLS.get(cell, BASE),
               cleaners=(S.CLEANER,) if cell != "none" else ())
    node_wait = near = 0.0
    prev = w.t
    while w.t < S.LIMIT_S and not w.orders_done():
        w.step()
        dt, prev = w.t - prev, w.t
        if cell == "none":
            continue
        g = w.grants()
        held, waiting, c = set(g.nodes_of(S.CLEANER)), g.waiting(), w.robots[S.CLEANER]
        for n in S.TRANSPORTS:
            r = w.robots[n]
            if held & set(waiting.get(n, ())):
                node_wait += dt
            elif r.run is not None and getattr(r.run, "stood", 0.0) > 0 and math.dist((r.x, r.y), (c.x, c.y)) < 0.6:
                near += dt
    return {"cell": cell, "seed": seed, "end": round(w.t, 1), "node_wait": round(node_wait, 1), "near": round(near, 1)}


if __name__ == "__main__":
    cells = sys.argv[1].split(",")
    seeds = [int(s) for s in sys.argv[2:]]
    with ProcessPoolExecutor(4) as ex:
        for res in ex.map(one, [(c, s) for c in cells for s in seeds]):
            print(json.dumps(res), flush=True)
