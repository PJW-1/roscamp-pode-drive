# ---- 홀에서는 미리 서지 않기(clean_no_prewait) 믹스인: 청소 줄을 운반 로봇의 예약 · 앞길 때문에 미리 막지 않는다 ----
from __future__ import annotations

from itertools import pairwise

from fleet_core.fleet_map import NAV_GOAL, WAIT
from fleet_core.fleet_map.geometry import point_segment_distance

from .routes import stretch_end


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
        """운반 로봇이 쥔 길과 다음에 받을 길 가운데 정해진 길(Nav2가 아닌 구간)과 겹치는가."""
        from .cleaning import _segments_gap
        pairs = list(pairwise(pts)) or [(pts[0], pts[0])]
        reach = self.params.clean_conflict_reach_m
        ways = [o.route.edges[o.route.done:stretch_end(self.site, o.route.edges, o.route.granted)]
                for o in self._robots.values() if o.name not in self._cleaners and o.route is not None]
        # 첫 길을 고르는 중이라 route가 없는 로봇은 막혀서 기다리는 구간으로 본다
        ways += [want.fixed for want in self._wants.values()]
        return any(_segments_gap(a, b, c, d) <= reach
                   for way in ways for e in way if e.mode != NAV_GOAL
                   for a, b in pairwise(e.points) for c, d in pairs)

    def _prewait_blocks(self, m, edges) -> tuple:
        """운반 로봇 m이 받으려는 정해진 길의 끝 지점 둘레에 그 지점을 쥐지 않은 청소 로봇이 있으면 그 이름들.
        청소 로봇이 쥐지 않고 지나는 동안 지점이 풀려도, 쥐고 있을 때처럼 벗어날 때까지 그 길을 주지 않는다."""
        from .cleaning import DETOUR, LINE
        if not self.params.clean_no_prewait or m.name in self._cleaners:
            return ()
        ends = {n for e in edges if e.mode != NAV_GOAL for n in (e.a, e.b) if n in self.site.nodes}
        out = []
        for name, job in self._cleaners.items():
            c = self._robots[name]
            if not c.placed:
                continue
            on_line = job.goal_id is not None and job.leg is not None and job.leg.kind in (LINE, DETOUR)
            rest = self._clean_rest(c, job) if on_line else [(c.x, c.y)]
            pairs = list(pairwise(rest)) or [(rest[0], rest[0])]
            if any(self.grants.node_holder(n) != name and min(
                    point_segment_distance(self.site.node_pose(n), a, b) for a, b in pairs) <= self.params.clean_reach_m
                   for n in ends):
                out.append(name)
        if out:
            self.grants.note_waiting(m.name, tuple(dict.fromkeys(e.b for e in edges)))
        return tuple(out)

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
        """다리가 지나는 도크 앞 자리(지도에 만들어 넣은 것이라 다리의 지점에는 없다)를 남이 쥐었거나 기다리면 그 까닭."""
        pts = leg.points
        for node in [f.node for f in self._fronts().values() if f.made]:
            pose = self.site.node_pose(node)
            if len(pts) < 2 or min(point_segment_distance(pose, a, b) for a, b in pairwise(pts)) > self.params.clean_reach_m:
                continue
            holder = self.grants.node_holder(node)
            if holder not in ("", m.name):
                return f"{node} is held by {holder}"
            for o in self._robots.values():
                if o.name not in self._cleaners and node in self._wanted(o):
                    return f"{o.name} waits for {node}"
        return ""

    def _prewait_nodes(self, m, leg) -> tuple:
        """줄이 쥘 지점: 남이 쥐었거나 기다리는 지점은 쥐지 않고 지난다."""
        wanted = {n for o in self._robots.values() if o is not m and o.name not in self._cleaners
                  for n in self._wanted(o)}
        held = self.grants.node_holder
        return tuple(n for n in leg.nodes if held(n) == m.name or (held(n) == "" and n not in wanted))
