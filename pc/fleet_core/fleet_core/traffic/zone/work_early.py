# ---- 줄 스테이션(v7 WORK) 꼬리 자리로 미리 출발하기(work_early) 믹스인 ----
from __future__ import annotations

from .routes import ARRIVE, needs, stretch_end

EARLY = "early"  # _candidates가 내는 후보 표시: 꼬리 자리 앞 조각 끝까지만 먼저 받는다


class WorkEarly:
    """줄 스테이션으로 가는 로봇이 줄에 서지 않았고, 꼬리 자리(queue 끝, v7 Q2)를 남이 쥐어 갈 자리가 없을 때
    (지금은 제자리 대기나 주차), 그 자리를 쥔 로봇이 지나가며 비울 ETA(_frees_in) + work_early_margin_s가
    내가 그 자리에 닿을 ETA(_eta_left_s, ARRIVE)보다 짧으면 그 자리 앞 마지막 조각 끝까지 먼저 받아 출발한다.
    꼬리 자리 노드는 비어야 잡는다(지금 _take 그대로). 그 전에 base 끝에 닿으면 거기서 선다.
    조건이 안 맞으면 이 후보는 없던 것처럼 넘어간다(_grab이 대기 기록을 남기지 않는다).
    끄면 후보를 내지 않는다.
    """

    def _early_spot(self, m, station) -> str:
        """미리 출발할 꼬리 자리. 끄거나 해당 없으면 ""."""
        if (not self.params.work_early or not station.line or m.node in station.queue
                or m.avoid.retreat_to):
            return ""
        spot = station.queue[-1]
        holder = self.grants.node_holder(spot)
        if holder in ("", m.name) or spot in self._reserved(m):
            return ""
        return spot

    def _take_early(self, m, route, spot: str) -> bool:
        """꼬리 자리 앞 조각 끝까지 잡았으면 True. 쥔 것 · 대기 기록은 실패하면 그대로다."""
        site, grants, start = self.site, self.grants, route.granted
        end = stretch_end(site, route.edges, start)
        if route.edges[end - 1].b != spot:
            return False
        holder = self._robots.get(grants.node_holder(spot))
        if holder is None or holder is m:
            return False
        frees = self._frees_in(holder, spot)
        if frees is None:
            return False
        # base는 조각 경계에서만 끝난다: 꼬리 자리 앞에서 끝나는 가장 먼 조각 끝
        ends = [cut[2] for cut in self._cut(route, start, 1) if cut[2] < end]
        if not ends:
            return False
        arrive = self._eta_left_s(m, route, end, ARRIVE)
        if arrive < frees + self.params.work_early_margin_s:
            return False
        upto = max(ends)
        zones, nodes, lanes = needs(route.edges[start:upto])
        if lanes or not grants.take(m.name, zones, nodes, lanes):
            return False
        route.granted = upto
        self._stop_wanting(m)
        self._event("INFO", "ZONE_GRANTED", f"{'+'.join(zones)} to {route.edges[upto - 1].b}",
                    m.name)
        self._event("INFO", "WORK_EARLY",
                    f"starts for {spot} before {holder.name} frees it: arrives in {arrive:.1f} s, "
                    f"freed in {frees:.1f} s", m.name)
        self._detours.note(m, route)
        return True
