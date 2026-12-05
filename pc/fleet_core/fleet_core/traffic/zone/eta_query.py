# ---- 다른 기능이 부르는 ETA 창구(eta_to_point) 믹스인 ----
from __future__ import annotations

import math

from .routes import ARRIVE, _nearest, _pieces, eta_speed, travel_s


def _entry_along(pieces, x: float, y: float, reach_m: float, start: float):
    """꺾은선을 따라 start(m)부터 가며 점 (x, y)의 reach_m 안에 처음 드는 거리(m). 안 들면 None."""
    walked = 0.0
    for (ax, ay), (bx, by) in pieces:
        length = math.dist((ax, ay), (bx, by))
        if walked + length < start:
            walked += length
            continue
        # 선분 a + u(b - a), u는 [lo, 1]: |a + u d - p|^2 <= r^2 의 가장 작은 u
        lo = max(0.0, (start - walked) / length) if length > 0.0 else 0.0
        dx, dy, fx, fy = bx - ax, by - ay, ax - x, ay - y
        qa, qb, qc = dx * dx + dy * dy, 2.0 * (fx * dx + fy * dy), fx * fx + fy * fy - reach_m ** 2
        if qa > 0.0:
            disc = qb * qb - 4.0 * qa * qc
            if disc >= 0.0:
                root = math.sqrt(disc)
                u0, u1 = (-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)
                if u1 >= lo and u0 <= 1.0:
                    return walked + max(u0, lo) * length
        walked += length
    return None


class EtaQuery:
    def eta_to_point(self, robot: str, x: float, y: float, reach_m: float = 0.1) -> float | None:
        """robot이 지금 route를 따라 점 (x, y)의 reach_m 안에 처음 들 때까지 남은 주행 시간(s).

        관제 ETA(_eta_left_s: eta_from_plan · 출발 보정 스위치를 따른다)로 그 edge 시작까지 재고,
        edge 안에서는 edge 선(nav_goal은 두 끝을 잇는 곧은 선)을 따라 반지름에 처음 드는 곳까지 eta_speed로 더한다.
        구역 · 노드 · 도크를 기다리는 시간은 넣지 않는다(달리는 시간만).
        이미 반지름 안이면 0. route가 없거나(서 있음, 주차) 쓸 수 없는 로봇, 남은 route가
        반지름에 들지 않으면 None. 지금 edge에서는 로봇 자리 앞쪽만 본다. 읽기만 한다.
        """
        m = self._robots.get(robot)
        if m is None or not m.available or m.route is None or m.route.stale:
            return None
        if math.dist((m.x, m.y), (x, y)) <= reach_m:
            return 0.0
        route = m.route
        if route.done >= len(route.edges):
            return None
        k, here = self._robot_on(m, route)
        for i in range(k, len(route.edges)):
            edge = route.edges[i]
            pieces = _pieces(edge)
            if not pieces:
                continue
            at = _entry_along(pieces, x, y, reach_m, here if i == k else 0.0)
            if at is None:
                continue
            speed = eta_speed(self.params, edge.mode)
            if i == k:
                return self._depart_left_s(m, route, i + 1) + (at - here) / speed
            if k == route.done:
                return self._eta_left_s(m, route, i, ARRIVE) + at / speed
            # 조각 안 뒤 edge를 달리는 중: route.done 기준인 _eta_left_s 대신 로봇 자리부터 잰다
            ahead = route.edges[k]
            return ((ahead.length - here) / eta_speed(self.params, ahead.mode)
                    + travel_s(self.params, route.edges[k + 1:i]) + at / speed)
        return None

    def _robot_on(self, m, route) -> tuple[int, float]:
        """(로봇이 있는 edge 번호, 그 edge 시작부터 로봇 자리까지 거리).
        route.done은 조각이 끝나야 넘어가므로 지금 조각(받은 cut)의 모든 edge 꺾은선에 투영한다
        (leg_left와 같은 방식). 조각을 모르면 보낸 끝(goal.edges)까지, 그것도 없으면 route.done edge만."""
        done, mo, goal = route.done, m.move_order, m.goal
        cut = (next((c for c in mo.cuts[:mo.given] if c[1] <= done < c[2]), None)
               if mo is not None else None)
        if cut is not None:
            end = cut[2]
        elif goal is not None and goal.edges > done:
            end = goal.edges
        else:
            end = done + 1
        edges = route.edges[done:min(end, len(route.edges))]
        owner = [j for j, e in enumerate(edges) for _ in _pieces(e)]
        pieces = [pc for e in edges for pc in _pieces(e)]
        if not pieces:
            return done, 0.0
        index, s = _nearest(pieces, m.x, m.y)
        j = owner[index]
        before = sum(math.dist(a, b) for e in edges[:j] for a, b in _pieces(e))
        return done + j, min(max(s - before, 0.0), edges[j].length)
