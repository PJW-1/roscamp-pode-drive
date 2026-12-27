# ---- 작업대로 돌아가는 통로 고르기(return_aisle) 믹스인: 통로마다 예상 시간을 견줘 중간 지점으로 알린다 ----
from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

from fleet_core.fleet_map import NAV_GOAL, Edge
from fleet_core.fleet_map.geometry import inside
from fleet_core.traffic.mission import (
    BLOCKED,
    OUT_OF_SERVICE,
    SELF_RECOVERING,
    TO_OUTBOUND,
    TO_PARK,
    TO_WORK,
)

from .base import HERE
from .goals import STANDING_WAIT_S, TRANSIT_WAIT_S
from .routes import eta_speed, travel_s

TIE_S = 1.0  # 예상 시간 차이가 이 안이면 짧은 쪽
SIDE_M = 0.05  # 통로 안에서 동쪽으로 이보다 덜 가면 마주 오는 것으로 본다
AUTO = object()  # 길을 짜는 출발 자리에서 새로 고른다


# ---- 고른 통로 기록: 어느 통로, 어디서 떠났나 ----
@dataclass(frozen=True)
class AislePick:
    id: str
    start: str


# ---- 시각을 붙인 꺾은선이 사각형을 지나는 동안: (든 때, 나간 때, 나간 x - 든 x, 끝이 안인가). 안 지나면 None ----
def span_in(rect, way):
    first = last = None
    for (ax, ay, at), (bx, by, bt) in pairwise(way):
        lo, hi = 0.0, 1.0
        for a, d, low, high in ((ax, bx - ax, rect[0], rect[2]), (ay, by - ay, rect[1], rect[3])):
            if abs(d) < 1e-12:
                lo, hi = (lo, hi) if low <= a <= high else (1.0, 0.0)
            else:
                u, v = sorted(((low - a) / d, (high - a) / d))
                lo, hi = max(lo, u), min(hi, v)
        if lo > hi:
            continue
        last = (ax + hi * (bx - ax), at + hi * (bt - at))
        first = first or (ax + lo * (bx - ax), at + lo * (bt - at))
    if first is None:
        return None
    return first[1], last[1], last[0] - first[0], inside(rect, way[-1][0], way[-1][1])


def timed(points, speed: float, start_s: float = 0.0) -> list:
    out = [(*points[0], start_s)]
    for a, b in pairwise(points):
        out.append((*b, out[-1][2] + math.dist(a, b) / speed))
    return out


class Aisles:
    """12-28 사용자 결정: 출고대 · 주차에서 작업대 줄(Q2)로 갈 때 가운데 · 남쪽 통로를 관제가 고른다.

    12-02의 "관제는 운반 로봇의 통로 선택을 묶지 않는다"는 return_aisle을 켰을 때는 적용하지 않는다.
    고른 통로는 중간 지점(지도 aisles의 via)을 거치는 Nav2 goal 둘로 알린다. 한 base에 들어 서지 않고 넘어가고,
    지나가기만 하므로 그 지점은 쥐지 않는다(앞뒤 두 로봇이 같은 통로를 쓸 수 있다). 통로 안의 회피는 Nav2가 한다.
    로봇이 떠난 뒤에는 그 통로가 막혔을 때만 바꾼다.
    """

    # ---- 고르기 ----
    def _pick_aisle(self, m, xy, start: str, lead_s: float = 0.0):
        """m이 xy에서 떠날 때 쓸 통로. 고르지 않으면 None."""
        site, now = self.site, self._clock()
        if not self.params.return_aisle or m.phase != TO_WORK or m.name in self._cleaners or not site.aisles:
            return None
        mine = next((a for a in site.aisles if m.aisle is not None and a.id == m.aisle.id), None)
        shut = {a.id: self._aisle_shut_by(m, a, start, now) for a in site.aisles}
        if mine is not None and not shut[mine.id]:
            return mine if self._before_via(mine, xy) else None
        if mine is None and xy[0] > min(a.rect[0] for a in site.aisles):
            return None  # 이미 통로에 들었거나 동쪽이다
        ways = {a: self._aisle_time(m, a, xy, lead_s) for a in site.aisles
                if not shut[a.id] and self._before_via(a, xy)}
        if not ways:
            return None
        least = min(s for s, _, _, _ in ways.values())
        best = min((a for a in ways if ways[a][0] <= least + TIE_S), key=lambda a: (ways[a][1], a.id))
        told = [f"{a.id} {ways[a][0]:.1f} s ({ways[a][1]:.2f} m, waits {ways[a][2]:.1f} s"
                f"{' for ' + ways[a][3] if ways[a][3] else ''})" if a in ways else f"{a.id} {shut[a.id] or 'is behind'}"
                for a in site.aisles]
        self._aisle_told[m.name] = f"{best.id} by {best.via}: {', '.join(told)}"
        return best

    def _before_via(self, aisle, xy) -> bool:
        return self.site.nodes[aisle.via].x - xy[0] > self.params.nav_pass_m

    def _aisle_time(self, m, aisle, xy, lead_s: float) -> tuple:
        """(예상 시간, 길이, 기다림, 기다리게 하는 로봇). 길이는 출발 자리부터 줄 입구까지."""
        site, v = self.site, eta_speed(self.params, NAV_GOAL)
        way = timed([*self._aisle_points(aisle, xy), site.node_pose(aisle.to)], v, lead_s)
        length = (way[-1][2] - lead_s) * v
        t_in, t_out, _, _ = span_in(aisle.rect, way)
        waits = [(self._aisle_wait_s(r, aisle, t_in, t_out), r.name) for r in self._robots.values() if r is not m]
        wait, who = max(waits, default=(0.0, ""))
        return length / v + wait, length, wait, who if wait > 0.0 else ""

    def _aisle_points(self, aisle, xy) -> list:
        # 통로 안에서 다시 고르면 어귀는 지난 것이다
        mouth = [] if inside(aisle.rect, *xy) else [(x, y) for _, x, y in aisle.way if math.dist((x, y), xy) > 1e-6]
        return [tuple(xy), *mouth, self.site.node_pose(aisle.via)]

    # ---- 막힌 통로: 로봇이 알린 물체가 그 안에 있거나, 그 통로로 가던 로봇이 막혔다 ----
    def _aisle_shut_by(self, m, aisle, start: str, now: float) -> str:
        for mark in self._marks.values():
            if inside(aisle.rect, mark.x, mark.y):
                return f"is blocked at ({mark.x:.2f}, {mark.y:.2f})"
        keys = [(aisle.via, aisle.to), (start, aisle.via), (HERE + m.name, aisle.via)]
        if m.aisle is not None:
            keys.append((m.aisle.start, aisle.via))
        if (self._aisle_shut.get(aisle.id, 0.0) > now
                or any(self._blocked.get(key, 0.0) > now for key in keys)):
            return "is blocked"
        return ""

    def _shut_aisle(self, edge, until: float) -> None:
        """물체 자리를 모르는 막힘: 그 통로로 가던 구간이면 통로를 모두에게 그때까지 닫는다."""
        if edge.aisle:
            self._aisle_shut[edge.aisle] = max(self._aisle_shut.get(edge.aisle, 0.0), until)

    # ---- 다른 로봇 때문에 기다릴 시간 ----
    def _aisle_wait_s(self, r, aisle, t_in: float, t_out: float) -> float:
        """t_in에 들어 t_out에 나갈 로봇이 r 때문에 기다릴 시간.

        마주 오는 로봇은 통로를 나갈 때까지, 앞서 가는 로봇은 뒤따라 나갈 때까지 기다린다.
        통로 안에 서 있거나 언제 나갈지 모르는 로봇은 길 값의 고정 시간(_standing_wait_s)이다.
        """
        if not r.placed or r.health.fault == OUT_OF_SERVICE:
            return 0.0
        way = self._timed_way(r)
        if way is None:
            return self._standing_wait_s(r) if inside(aisle.rect, r.x, r.y) else 0.0
        span = span_in(aisle.rect, way)
        if span is None:
            return 0.0
        came, left, east, stays = span
        if stays:
            return self._standing_wait_s(r) if came < t_out else 0.0
        if came >= t_out or left <= t_in:
            return 0.0
        if east < SIDE_M:
            return left - t_in
        return max(0.0, left - t_out) if came <= t_in else 0.0

    def _standing_wait_s(self, r) -> float:
        """통로 안에 서 있거나 언제 나갈지 모르는 로봇의 고정 시간. 길 값(_node_wait, _cost)과 같은 값이다."""
        job = self._cleaners.get(r.name)
        if not r.available:
            return STANDING_WAIT_S
        if r.goal is not None or (job is not None and job.goal_id is not None):
            return TRANSIT_WAIT_S
        if r.phase not in (TO_WORK, TO_OUTBOUND, TO_PARK):
            return STANDING_WAIT_S
        return self.params.dock_wait_estimate_s

    def _timed_way(self, r):
        """달리는 로봇이 앞으로 지날 점과 시각 [(x, y, s)]. 보고한 경로(move_plan)가 있으면 그 길로.
        서 있거나 언제 지날지 모르면 None."""
        job = self._cleaners.get(r.name)
        if (not r.available or r.goal is None and (job is None or job.goal_id is None)
                or r.report.robot_state in (BLOCKED, SELF_RECOVERING)):
            return None
        p, route = self.params, r.route
        if job is not None and job.leg is not None:
            pts = self._clean_rest(r, job)
            return timed(pts, eta_speed(p, self._mode(r))) if len(pts) > 1 else None
        if route is None or route.stale or route.finished or self._held_up(r):
            return None
        end, way = route.done, [(r.x, r.y, 0.0)]
        found = self._plan_on_leg(r)
        if found is not None:
            end, i, pts = found
            way = timed([(r.x, r.y), *pts[i + 1:]], eta_speed(p, NAV_GOAL))
        for edge in route.edges[end:]:
            way.extend(timed([way[-1][:2], *edge.points[1:]], eta_speed(p, edge.mode), way[-1][2])[1:])
        return way if len(way) > 1 else None

    # ---- 고른 통로를 길에 넣기: Q2로 끝나는 nav_goal 사슬을 (출발 -> 중간 지점, 중간 지점 -> Q2)로 ----
    def _by_aisle(self, m, edges, pick=AUTO):
        if not self.params.return_aisle or not edges or not self.site.aisles or pick is None:
            return edges
        to = self.site.aisles[0].to
        end = next((k + 1 for k, edge in enumerate(edges) if edge.mode == NAV_GOAL and edge.b == to), 0)
        if not end:
            return edges
        first = end - 1
        while first > 0 and edges[first - 1].mode == NAV_GOAL:
            first -= 1
        chain = edges[first:end]
        xy = chain[0].points[0]
        if pick is AUTO:
            pick = self._pick_aisle(m, xy, chain[0].a, travel_s(self.params, edges[:first]))
        if pick is None or not self._before_via(pick, xy):
            return edges
        zones = dict.fromkeys(zone for edge in chain for zone in edge.zones)
        return [*edges[:first], *self._aisle_edges(pick, chain[0].a, xy, zones), *edges[end:]]

    def _aisle_edges(self, aisle, start: str, xy, zones) -> list:
        points = tuple(self._aisle_points(aisle, xy))
        passes = () if inside(aisle.rect, *xy) else tuple(name for name, _, _ in aisle.way if name and name != start)
        length = sum(math.dist(a, b) for a, b in pairwise(points))
        return [Edge(start, aisle.via, NAV_GOAL, "", points, tuple(zones), length, aisle=aisle.id, passes=passes),
                self.site.edge(aisle.via, aisle.to)]

    # ---- 떠난 통로 기록과 지우기 ----
    def _note_aisle(self, m, route) -> None:
        edge = next((e for e in route.edges[route.done:route.granted] if e.aisle), None)
        if edge is None or (m.aisle is not None and m.aisle.id == edge.aisle):
            return
        code = "AISLE_CHOSEN" if m.aisle is None else "AISLE_CHANGED"
        was = "" if m.aisle is None else f"; left {m.aisle.id}"
        m.aisle = AislePick(edge.aisle, edge.a or HERE + m.name)
        self._event("INFO", code, self._aisle_told.get(m.name, edge.aisle) + was, m.name)

    def _watch_aisle(self, m) -> None:
        """줄 입구에 닿았거나 통로를 동쪽으로 벗어났거나 갈 곳이 바뀌면 고른 통로를 잊는다."""
        if m.aisle is None:
            return
        aisle = next(a for a in self.site.aisles if a.id == m.aisle.id)
        if m.phase != TO_WORK or m.node == aisle.to or m.x > aisle.rect[2]:
            m.aisle = None
