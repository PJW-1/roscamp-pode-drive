# ---- 길 값에 더할 기다림을 자리가 빌 예상 시각으로 재기(wait_from_eta) 믹스인 ----
from __future__ import annotations

from fleet_core.fleet_map import DOCK_IN, LANE, NAV_GOAL, shortest_path
from fleet_core.traffic.mission import TO_OUTBOUND, TO_WORK

from .aisles import span_in
from .merge_pace import DockUse
from .progress import release_gap
from .routes import ARRIVE, NOW, eta_speed, speed

KEEP_WAY_S = 5.0  # 달리는 중에는 이보다 많이 빨라질 때만 가던 길을 바꾼다


class Waits:
    """기다릴 시간 = max(0, 자리가 비는 때 - 내가 기다릴 자리에 닿는 때).

    로봇은 설 수 있는 노드에서 그다음 설 수 있는 노드까지의 구역과 노드를 한꺼번에 허락받는다(_take). 그래서
    "닿는 때"는 그 구간을 시작하는 노드에 닿는 때다. 한 구간에서 여러 자리를 기다리면 가장 늦게 비는 것만 기다린다.
    비는 때를 모르면 None을 돌려주고, 길 값은 지금의 고정값을 쓴다. 끄면 이 파일은 길 값에 관여하지 않는다.
    """

    # ---- 길을 따라가는 시계 ----
    def _walk(self, at: tuple, edge, seconds: float) -> tuple:
        p = self.params
        wait = max(0.0, seconds - edge.price_m / speed(p, edge.mode))
        come = at[0] + wait + edge.length / eta_speed(p, edge.mode)
        return come, come if self.site.can_wait(edge.b) else at[1] + wait

    def _walked(self, cost, edges, at: tuple = NOW) -> tuple:
        if self.params.wait_from_eta:
            for edge in edges:
                at = self._walk(at, edge, cost(edge, at))
        return at

    def _end_of(self, m, route, end: int) -> tuple:
        """달리는 로봇이 route의 end번째 구간 끝(설 수 있는 노드)에 닿는 때."""
        if not self.params.wait_from_eta:
            return NOW
        left = self._eta_left_s(m, route, end, ARRIVE)
        return left, left

    # ---- 길 찾기와 길 값의 합 ----
    def _shortest(self, start: str, goal: str, cost, at: tuple):
        if not self.params.wait_from_eta:
            return shortest_path(self.site, start, goal, cost)
        return shortest_path(self.site, start, goal, cost, at, self._walk)

    def _spent(self, cost, edges, at: tuple = NOW) -> float:
        if not self.params.wait_from_eta:
            return sum(cost(edge) for edge in edges)
        total = 0.0
        for edge in edges:
            seconds = cost(edge, at)
            total, at = total + seconds, self._walk(at, edge, seconds)
        return total

    # ---- 예측이 흔들려도 가던 길을 지키기 ----
    def _keeps_way(self, cost, old, fresh, at: tuple) -> bool:
        """가던 길로 갈 수 있고 새 길이 KEEP_WAY_S보다 많이 빠르지 않다. 고른 통로가 다르면 막혀서 바꾼 것이라 따른다."""
        if not self.params.wait_from_eta or {e.aisle for e in old} != {e.aisle for e in fresh}:
            return False
        # 끝의 도킹 구간은 두 길이 같고, 앞 자리에 서기 전에는 값이 inf다
        was, now = (self._spent(cost, [e for e in way if e.mode != DOCK_IN], at) for way in (old, fresh))
        return was - now <= KEEP_WAY_S

    # ---- 구역이 빌 때까지 ----
    def _zone_free_in(self, m, edge, zone: str, others: list, now: float):
        """zone에 내가 들 자리가 날 때까지 남은 시간(s). 기다릴 까닭이 없거나 모르면 None."""
        p, spec, holders = self.params, self.site.zones[zone], [self._robots[name] for name in others]
        if edge.a and self.site.nodes[edge.a].zone == zone:
            return 0.0  # 그 구역 안의 노드에서 떠난다: 거기까지 갔으면 이미 허락받았다
        if spec.kind == LANE:
            if (self.grants.lane_direction(zone) != edge.a or len(others) >= spec.capacity
                    or not all(h.available for h in holders)):
                return None
            return max(0.0, self.grants.last_entry(zone) + p.lane_follow_gap_s - now)
        if len(others) < spec.capacity:
            return None
        station = next((s for s in self.site.stations.values() if self.site.nodes[s.dock].zone == zone), None)
        if station is not None and m.phase in (TO_WORK, TO_OUTBOUND) and m.dest == station.id:
            return self._dock_free_in(m, station, now)
        left = sorted(s for s in (self._leaves_in(h, spec, station, now) for h in holders) if s is not None)
        need = len(others) - spec.capacity + 1  # 이만큼 나가야 내 자리가 난다
        return left[need - 1] if len(left) >= need else None

    def _leaves_in(self, h, spec, station, now: float):
        """h가 구역을 놓을 때까지 남은 시간(s): 몸이 놓는 거리(release_gap)만큼 벗어나는 때. 안에 서거나 모르면 None."""
        if not h.available:
            return None
        if station is not None:
            use = self._dock_uses.get(station.dock, DockUse())
            if use.holder == h.name:
                return max(0.0, use.mean_s(self.params.dock_wait_estimate_s) - (now - use.since))
        way = self._timed_way(h)
        if way is None:
            return None
        gap = release_gap(self.params)
        spans = [span_in((x0 - gap, y0 - gap, x1 + gap, y1 + gap), way) for x0, y0, x1, y1 in spec.rects]
        if any(span is not None and span[3] for span in spans):
            return None
        return max((span[1] for span in spans if span is not None), default=0.0)

    # ---- 남이 서 있는 자리가 빌 때까지 ----
    def _node_free_in(self, m, node: str, now: float):
        """도크 앞 자리나 대기 자리를 쥔 로봇이 놓을 때까지 남은 시간(s). 고장 · 주차 · 모르는 까닭이면 None."""
        h = self._robots.get(self.grants.node_holder(node))
        if h is None or h is m or h.goal is not None or not h.available or h.dest not in self.site.stations:
            return None
        station = self.site.stations[h.dest]
        if node == self._front(station.dock):
            # 도킹한 로봇은 도크를 떠날 때까지 앞 자리도 쥔다
            use = self._dock_uses.get(station.dock, DockUse())
            mean = use.mean_s(self.params.dock_wait_estimate_s)
            return max(0.0, mean - (now - use.since)) if use.holder == h.name else mean
        if (h.phase not in (TO_WORK, TO_OUTBOUND) or node not in station.queue or h.node != node
                or not self._stays_for(h, station)):
            return None  # 도크를 기다리며 선 것이 아니다
        leaves = self._is_next(h, station.id) and self._dock_free(h, station.dock)
        free = 0.0 if leaves else self._dock_free_in(h, station, now)
        return None if free is None else free + self.params.node_clear_m / eta_speed(self.params, NAV_GOAL)
