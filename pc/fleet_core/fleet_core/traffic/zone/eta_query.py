# ---- 다른 기능이 부르는 ETA 창구(eta_to_point) 믹스인 ----
from __future__ import annotations

import math

from fleet_core.fleet_map.geometry import point_segment_distance

from .routes import ARRIVE, _pieces, along, eta_speed


class EtaQuery:
    def eta_to_point(self, robot: str, x: float, y: float, reach_m: float = 0.1) -> float | None:
        """robot이 지금 route를 따라 점 (x, y)의 reach_m 안에 처음 닿을 때까지 남은 주행 시간(s).

        관제 ETA(_eta_left_s: eta_from_plan · 출발 보정 스위치를 따른다)로 그 edge 시작까지 재고,
        edge 안에서는 edge 선(nav_goal은 두 끝을 잇는 곧은 선)을 따라 eta_speed로 더한다.
        구역 · 노드 · 도크를 기다리는 시간은 넣지 않는다(달리는 시간만).
        route가 없거나(서 있음, 주차) 쓸 수 없는 로봇, 남은 route가 점에 닿지 않으면 None.
        지금 edge에서 점을 이미 지났으면 다음 edge부터 본다. 읽기만 하고 상태를 바꾸지 않는다.
        """
        m = self._robots.get(robot)
        if m is None or not m.available or m.route is None or m.route.stale:
            return None
        route = m.route
        for i in range(route.done, len(route.edges)):
            edge = route.edges[i]
            pieces = _pieces(edge)
            if not pieces or min(point_segment_distance((x, y), a, b)
                                 for a, b in pieces) > reach_m:
                continue
            at = along(edge, x, y)
            if i == route.done:
                ahead = at - along(edge, m.x, m.y)
                if ahead < -reach_m:
                    continue  # 이 edge에서는 이미 지났다
                if math.dist((m.x, m.y), (x, y)) <= reach_m:
                    return 0.0
                return (self._depart_left_s(m, route, i + 1)
                        + max(0.0, ahead) / eta_speed(self.params, edge.mode))
            return (self._eta_left_s(m, route, i, ARRIVE)
                    + at / eta_speed(self.params, edge.mode))
        return None
