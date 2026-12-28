"""떠나는 길마다 고정값과 예측값이 본 기다림, 실제로 기다린 시간을 적는다. 관제의 결정은 바꾸지 않는다(읽기만 한다)."""
from __future__ import annotations

import math
from dataclasses import replace

SEEKING, DOCKED = ("TO_WORK", "TO_OUTBOUND"), ("DOCKING", "AT_STATION")
STANDING_S = 300.0


class WaitLog:
    """길을 관제가 처음 내밀었을 때(허락받기 전 포함) 두 값을 재고, 그 길로 도크에 도킹하기 시작할 때까지 기다린 시간을 더한다.

    실제로 기다린 시간: 로봇이 서 있고, 받은 명령이 없거나 주문의 base 끝에서 다음 허락을 기다리는 시간(run.py의 "구역 앞 기다림"과 같다).
    주차 칸으로 가는 길과 가다가 버린 길은 뺀다.
    """

    def __init__(self, traffic, clock):
        self.t, self.clock, self.samples, self.dropped, self.kept = traffic, clock, [], 0, 0
        self.offers: dict[str, dict] = {}  # 로봇 -> {(단계, 구간들): 적는 중인 길}
        self.open: dict[str, tuple] = {}  # 로봇 -> (떠난 route, 적는 중인 길)
        self._take, self._keeps = traffic._take, traffic._keeps_way
        traffic._take, traffic._keeps_way = self._on_take, self._on_keep

    def _on_keep(self, *args) -> bool:
        kept = self._keeps(*args)
        self.kept += kept
        return kept

    def _on_take(self, m, route):
        t = self.t
        new = (route is not m.route and not route.granted and m.phase in SEEKING and m.name not in t._cleaners
               and route.goal == t.site.stations[m.dest].dock)
        if new:
            mine, key = self.offers.setdefault(m.name, {}), (m.phase, tuple((e.a, e.b) for e in route.edges))
            if key not in mine:
                mine[key] = {"robot": m.name, "t": round(self.clock(), 1), "to": route.goal, "real": 0.0,
                             **self._look(m, route.edges)}
        want = self._take(m, route)
        if new and want is None:
            self.open[m.name] = (route, mine[key])
            self.offers.pop(m.name)
        return want

    # ---- 두 값: 지금 길 값에 들어가는 기다림의 합 ----
    def _look(self, m, edges) -> dict:
        from fleet_core.fleet_map import DOCK, DOCK_IN, LANE, SHARED
        t, params, now = self.t, self.t.params, self.clock()
        edges = [e for e in edges if e.mode != DOCK_IN]  # 도킹 구간은 길 값에 넣지 않는다(앞 자리에 서기 전에는 inf)
        t._share_cost = lambda _m: None  # 청소 띠(clean_share)는 두 값에 똑같이 더해지므로 뺀다
        added, _ = self._sum(m, edges, False)
        eta, _ = self._sum(m, edges, True)
        kinds, blind, docked = set(), False, 0.0
        t.params = replace(params, wait_from_eta=True)
        docks = {t.site.nodes[s.dock].zone for s in t.site.stations.values()}
        for e in edges:
            for zone in e.zones:
                holders, spec = t.grants.holders(zone), t.site.zones[zone]
                others = [n for n in holders if n != m.name]
                if not others or m.name in holders:
                    continue
                if spec.kind == SHARED and len(others) < spec.capacity:
                    continue
                if spec.kind == LANE:
                    if t.grants.lane_direction(zone) != e.a or len(others) >= spec.capacity:
                        continue  # 마주 오거나 자리가 없는 급행: 이번에 바꾸지 않은 값
                    kinds.add("lane")
                else:
                    kinds.add("dock" if spec.kind == DOCK and zone in docks else "full")
                blind |= t._zone_free_in(m, e, zone, others, now) is None
            fixed = 0.0 if e.aisle else t._node_wait(m, e.b)
            if fixed and t._node_free_in(m, e.b, now) is None:
                blind = True
            elif fixed == STANDING_S:
                docked += fixed  # 도킹한 로봇이 함께 쥔 앞 자리
        t.params = params
        del t._share_cost
        return {"added": round(added, 2), "fixed": round(added - docked, 2), "eta": round(eta, 2), "blind": blind,
                "kinds": sorted(kinds)}

    def _sum(self, m, edges, on: bool) -> tuple:
        from fleet_core.traffic.zone.routes import NOW, speed
        t, params = self.t, self.t.params
        t.params = replace(params, wait_from_eta=on)
        cost, at, total = t._cost(m), NOW, 0.0
        for e in edges:
            seconds = cost(e, at)
            total, at = total + seconds - e.price_m / speed(params, e.mode), t._walk(at, e, seconds)
        t.params = params
        return total, at

    # ---- 걸음마다: 기다린 시간을 더하고, 도킹을 시작했거나 길을 버렸으면 닫는다 ----
    def step(self, waiting: dict, dt: float) -> None:
        for name, waits in waiting.items():
            m = self.t._robots[name]
            if waits:
                for s in (*self.offers.get(name, {}).values(), *([self.open[name][1]] if name in self.open else [])):
                    s["real"] += dt
            if name in self.open and (m.route is not self.open[name][0] or m.phase not in SEEKING):
                _, sample = self.open.pop(name)
                if m.phase in DOCKED:
                    sample["real"] = round(sample["real"], 1)
                    if all(math.isfinite(sample[k]) for k in ("added", "eta")):
                        self.samples.append(sample)
                else:
                    self.dropped += 1
            if m.phase not in SEEKING:
                self.offers.pop(name, None)
