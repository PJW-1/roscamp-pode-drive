# ---- 홀에서는 미리 서지 않기(clean_no_prewait) 믹스인: 청소 줄을 운반 로봇의 예약 · 앞길 때문에 미리 막지 않는다 ----
from __future__ import annotations

from itertools import pairwise

from fleet_core.fleet_map import NAV_GOAL, WAIT
from fleet_core.fleet_map.geometry import point_segment_distance


class CleanPrewait:
    """켜면 청소 줄(돌아가기 포함)에서 남이 쥔 지점 · 앞길 띠 · base 가까움을 보지 않는다.

    남기는 것: 운반 로봇이 설 자리(대기 지점, 도크 앞 자리)는 그 로봇이 오는 동안 비워 두고, 가까이 선 로봇과
    0.30 m 안 다가옴(clean_yield_near_m), 구역 잠금은 그대로 본다. 줄이 아닌 다리는 바꾸지 않는다.
    운반 로봇이 정해진 길로 곧 지날 구간과 겹치는 줄도 바꾸지 않는다: 그 길에서는 충돌 검사가 꺼져 있어 피하거나 서지 않는다.
    """

    def _no_prewait(self, leg) -> bool:
        from .cleaning import DETOUR, LINE
        return (self.params.clean_no_prewait and leg is not None and leg.kind in (LINE, DETOUR)
                and not self._on_fixed_way(leg.points))

    def _no_prewait_here(self, m, job) -> bool:
        """서 있는 청소 로봇이 곧 다음 줄을 보낼 차례인가. 줄 앞에서 기다리는 중이면 전처럼 앞길을 본다."""
        from .cleaning import LINES
        return (self.params.clean_no_prewait and job.stage == LINES and job.wait_line is None
                and bool(job.queue) and not self._on_fixed_way([(m.x, m.y)]))

    def _on_fixed_way(self, pts) -> bool:
        """운반 로봇이 쥔 길과 바로 다음 구간 가운데 정해진 길(Nav2가 아닌 구간)과 겹치는가."""
        from .cleaning import _segments_gap
        pairs = list(pairwise(pts)) or [(pts[0], pts[0])]
        reach = self.params.clean_conflict_reach_m
        return any(_segments_gap(a, b, c, d) <= reach
                   for o in self._robots.values() if o.name not in self._cleaners and o.route is not None
                   for e in o.route.edges[o.route.done:o.route.granted + 1] if e.mode != NAV_GOAL
                   for a, b in pairwise(e.points) for c, d in pairs)

    def _will_stand(self, node: str, robot: str) -> bool:
        """그 로봇이 설 자리인가: 대기 지점, 도크 앞 자리(주차 칸 앞은 그 칸으로 갈 때만)."""
        if self.site.nodes[node].kind == WAIT:
            return True
        m = self._robots.get(robot)
        goal = m.route.goal if m is not None and m.route is not None else ""
        return any(f.node == node and (f.made or dock == goal) for dock, f in self._fronts().items())

    def _fronts(self) -> dict:
        return getattr(self.site, "fronts", {})

    def _front_held(self, m, leg) -> str:
        """다리가 지나는 도크 앞 자리(지도에 만들어 넣은 것이라 다리의 지점에는 없다)를 남이 쥐었으면 그 까닭."""
        pts = leg.points
        for f in self._fronts().values():
            holder = self.grants.node_holder(f.node) if f.made else ""
            if holder in ("", m.name) or len(pts) < 2:
                continue
            pose = self.site.node_pose(f.node)
            if min(point_segment_distance(pose, a, b) for a, b in pairwise(pts)) <= self.params.clean_reach_m:
                return f"{f.node} is held by {holder}"
        return ""

    def _prewait_nodes(self, m, leg) -> tuple:
        """줄이 쥘 지점: 남이 쥐었거나 기다리는 지점은 쥐지 않고 지난다."""
        wanted = {n for o in self._robots.values() if o is not m and o.name not in self._cleaners
                  for n in self._wanted(o)}
        held = self.grants.node_holder
        return tuple(n for n in leg.nodes if held(n) == m.name or (held(n) == "" and n not in wanted))
