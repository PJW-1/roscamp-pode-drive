# ---- 곧 비워질 대기 자리 기다리기(queue_spot_wait) 믹스인 ----
from __future__ import annotations

import math
from dataclasses import dataclass

from fleet_core.fleet_map import SHARED, shortest_path

from .routes import ARRIVE, speed

# 이보다 오래 안 본 기다림 기록은 끝난 것으로 본다(서서 기다리는 동안은 tick마다 본다)
SPOT_WAIT_GAP_S = 2.0


@dataclass
class SpotWait:
    spot: str
    node: str
    since: float
    seen: float
    ended: bool = False
    freed: bool = False  # 기다리던 자리가 비어서 끝났다: 선 자리에서 그 자리를 먼저 고른다


class SpotWaits:
    """줄 아닌 스테이션(출고)으로 가는 로봇이 노드에 서 있고,
    남이 쥔 것을 빼고 잰 가장 싼 대기 자리를 남이 지나가며 쥐었고,
    그 로봇이 그 자리에 곧(queue_spot_soon_s 안) 닿으면
    다른 자리 · 주차를 고르지 않고 선 자리에서 기다린다.
    비면 그 자리를 먼저 고른다. queue_spot_wait_max_s가 지나면 지금 규칙으로 돌아간다.
    기다림은 후보를 내지 않는 것뿐이고 쥔 것은 그대로다.
    """

    def _spot_wait(self, m, station) -> tuple[bool, str]:
        """(기다리나, 먼저 고를 대기 자리). 끄면 (False, "")."""
        p, now = self.params, self._clock()
        if (not p.queue_spot_wait or station.line or not self._on_node(m)
                or m.avoid.retreat_to):
            return False, ""
        sw = m.spot_wait
        if sw is not None and (now - sw.seen > SPOT_WAIT_GAP_S or sw.node != m.node):
            sw = m.spot_wait = None
        reserved = self._reserved(m)
        prices = {spot: self._free_price(m, spot) for spot in station.queue
                  if spot not in reserved}
        best = min(prices, key=lambda spot: (prices[spot], spot), default=None)
        if best is None or math.isinf(prices[best]):
            self._spot_wait_end(m, now, "no way to a waiting spot")
            return False, ""
        holder = self._robots.get(self.grants.node_holder(best))
        if holder is None or holder is m:
            self._spot_wait_end(m, now, f"{best} is free", freed=True)
            sw = m.spot_wait
            return False, best if sw is not None and sw.freed and sw.spot == best else ""
        soon = self._frees_in(holder, best)
        if sw is None:
            if soon is None or soon > p.queue_spot_soon_s:
                return False, ""
            sw = m.spot_wait = SpotWait(best, m.node, now, now)
            self._event("INFO", "QUEUE_SPOT_WAIT", f"waits at {m.node} for {best}: {holder.name} "
                        f"passes it in {soon:.1f} s", m.name)
        if sw.ended:
            sw.seen = now
            return False, ""
        if sw.spot != best or soon is None:
            self._spot_wait_end(m, now, f"{best} is not freed by a passing robot")
            return False, ""
        if now - sw.since >= p.queue_spot_wait_max_s:
            self._spot_wait_end(m, now, f"{best} is still held by {holder.name}")
            return False, ""
        sw.seen = now
        if m.watch.wait.since is None:
            m.watch.wait.since = now
        m.watch.wait.key = (best,)
        return True, ""

    def _free_price(self, m, spot: str) -> float:
        """남이 쥔 것을 빼고 잰 길 값(s): 비어 있으면 어느 자리가 가장 싼가."""
        p, now, barred = self.params, self._clock(), m.name in self._cleaners

        def cost(edge) -> float:
            if self._blocked.get((edge.a, edge.b), 0.0) > now:
                return math.inf
            if barred and any(self.site.zones[z].kind != SHARED for z in edge.zones):
                return math.inf
            return edge.price_m / speed(p, edge.mode)
        edges = shortest_path(self.site, m.node, spot, cost)
        return math.inf if not edges else sum(cost(edge) for edge in edges)

    def _spot_wait_end(self, m, now: float, why: str, freed: bool = False) -> None:
        sw = m.spot_wait
        if sw is not None:
            sw.seen = now
        if sw is not None and not sw.ended:
            sw.ended, sw.freed = True, freed
            if m.watch.wait.key == (sw.spot,):
                m.watch.wait.clear()
            self._event("INFO", "QUEUE_SPOT_WAIT_END", f"{why} after {now - sw.since:.1f} s",
                        m.name)

    def _frees_in(self, h, spot: str):
        """h가 쥔 대기 자리 spot을 지나가며 놓을 때까지의 ETA(s). 그 자리에 설 것 같으면 None."""
        route, mo = h.route, h.move_order
        if (route is None or route.stale or route.goal == spot or not h.available
                or h.goal is None or (mo is not None and mo.waiting)):
            return None
        index = next((i for i, edge in enumerate(route.edges) if edge.b == spot), None)
        if index is None:
            return None
        if index < route.done:
            return 0.0  # 이미 지나갔고 놓기만 남았다
        return self._eta_left_s(h, route, index + 1, ARRIVE)
