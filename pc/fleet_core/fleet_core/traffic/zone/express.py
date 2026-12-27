# ---- 작업대에서 출고대로는 직원통로로만(outbound_express) 믹스인 ----
from __future__ import annotations

import math

from fleet_core.fleet_map import DOCK_IN, LANE, SHARED, shortest_path
from fleet_core.traffic.mission import TO_OUTBOUND

from .routes import ARRIVE, eta_speed


class Express:
    """12-28 사용자 결정: 직원통로(급행)에 앞 로봇이 있어도 가운데 통로로 돌지 않고 간격을 두고 뒤따른다.

    직원통로가 막힘으로 표시된 동안만 가운데 통로로 나간다. 끄면 길 값이 싼 쪽이다(전과 같다).
    """

    def _lane_spots(self, m) -> list:
        """가는 스테이션의 대기 자리 가운데 한 줄 구역 안의 것(급행 서쪽 끝)."""
        station = self.site.stations.get(m.dest) if m.dest else None
        if station is None or m.phase != TO_OUTBOUND:
            return []
        return [spot for spot in station.queue if self.site.zones[self.site.nodes[spot].zone].kind == LANE]

    def _side_exits(self, m) -> frozenset:
        """작업 도크에서 급행을 거치지 않고 넓은 곳으로 나가는 이음. 끄거나 급행이 막혔으면 비어 있다."""
        site, now = self.site, self._clock()
        if not self.params.outbound_express or not self._lane_spots(m):
            return frozenset()
        dock = site.stations[self._work].dock
        side = frozenset((edge.a, edge.b) for edge in site.edges_from(dock)
                         if site.zones[site.nodes[edge.b].zone].kind == SHARED)
        goal = site.stations[m.dest].dock
        way = shortest_path(site, dock, self._front(goal) or goal,
                            lambda edge: math.inf if (edge.a, edge.b) in side else edge.price_m)
        blocked = way is None or any(self._blocked.get((edge.a, edge.b), 0.0) > now for edge in way)
        return frozenset() if blocked else side

    def _express_spots(self, m) -> list:
        """작업 도크에 선 로봇이 급행으로만 갈 때 노릴 대기 자리. 남이 쥐었어도 그 자리를 기다린다."""
        if not self._on_node(m) or m.node != self.site.stations[self._work].dock or not self._side_exits(m):
            return []
        return self._lane_spots(m)

    # ---- 뒤따르기: 앞 로봇이 지나가며 쥔 급행 끝자리를, 놓는 대로 받기로 하고 떠난다 ----
    def _follow_ahead(self, m, route, start: int, end: int) -> list:
        """받기로 한 자리들. 앞 로봇이 그 자리를 지나 끝까지 허락받아 막힘없이 달리고, 내가 닿기 lane_follow_gap_s 전에 비울 때만."""
        p, spots, claims = self.params, self._lane_spots(m) if self.params.outbound_express else [], []
        for i in range(start, end):
            spot = route.edges[i].b
            h = self._robots.get(self.grants.node_holder(spot)) if spot in spots else None
            frees = None if h is None or h is m else self._frees_in(h, spot)
            if frees is None:
                continue
            ahead = h.route
            index = next(k for k, edge in enumerate(ahead.edges) if edge.b == spot)
            last = len(ahead.edges) - (ahead.edges[-1].mode == DOCK_IN)
            clear = frees + p.node_clear_m / eta_speed(p, ahead.edges[index].mode)
            if (ahead.granted >= last > index + 1
                    and clear + p.lane_follow_gap_s <= self._eta_left_s(m, route, i + 1, ARRIVE)
                    and self.grants.claim(m.name, spot)):
                claims.append(spot)
        return claims
