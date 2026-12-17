# ---- 남이 쥔 지점 먼저 지나가기(clean_pass_held) 믹스인: 운반 로봇이 오기 전에 닦고 빠질 수 있으면 기다리지 않는다 ----
from __future__ import annotations

import math
import re
from dataclasses import replace
from itertools import pairwise

from fleet_core.fleet_map import FOLLOW_PATH
from fleet_core.fleet_map.geometry import point_segment_distance, sample
from fleet_core.traffic.mission import AT_STATION, DOCKING

from .clean_share import FAR_M
from .clean_share import reach as share_reach
from .eta_query import SAME_GAP_M
from .routes import eta_speed, heading

_HELD = re.compile(r"^\S+ is held by (?P<robot>\S+)$")
STEP_M = 0.05  # 남은 길에서 시각을 재는 간격


def _gap(p, pts) -> float:
    if len(pts) == 1:
        return math.dist(p, pts[0])
    return min(point_segment_distance(p, a, b) for a, b in pairwise(pts))


class CleanPass:
    """먼저 지나가는 다리(Leg.passing)에서는 그 로봇의 예약 · base · 띠와의 겹침을 도착 예상 시간으로 본다.

    지점은 쥐지 않는다(운반 로봇의 예약은 그대로). 다른 로봇과의 검사, 가까이 선 로봇, 기다리는 지점,
    다가옴(clean_yield_near_m), 구역 잠금은 바꾸지 않는다.
    """

    def _pass_held(self, m, job, k: int, leg, why: str):
        """줄 k의 다리가 남이 쥔 지점에 막혔을 때 먼저 지나갈 다리. 기다려야 하면 None."""
        if not self.params.clean_pass_held or leg is None:
            return None
        passing = ()
        while True:
            hit = _HELD.match(why)
            name = hit.group("robot") if hit else ""
            if name not in self._robots or name in self._cleaners or name in passing:
                return None
            passing += (name,)
            first, why = self._clean_admit(m, replace(leg, passing=passing))
            if not why:
                break
        said = ", ".join(f"{n}: {self._pass_spare(m, leg.points, self._robots[n])[1]}" for n in passing)
        self._event("INFO", "CLEAN_PASS_HELD", f"line {k} before {said}", m.name)
        return first

    def _pass_late(self, m, pts, other) -> str:
        """pts를 다 지나기 전에 운반 로봇이 올 수 있으면 그 까닭, 여유가 있으면 ""."""
        spare, said = self._pass_spare(m, pts, other)
        return "" if spare > self.params.pass_margin_s else f"{other.name} {said}"

    def _pass_rest(self, m, job) -> list:
        """다리에서 아직 가지 않은 꺾은선(지금 자리부터). 지나온 거리를 기억해 앞으로만 옮기고, 비슷하게
        가까운 자리가 여럿이면 앞의 것을 골라 되돌아오는 다리의 안 간 구간을 빼지 않는다."""
        here, pts = (m.x, m.y), job.leg.points
        last = job.pass_at[1] if job.pass_at is not None and job.pass_at[0] == job.goal_id else 0.0
        spots, walked = [], 0.0
        for i, (a, b) in enumerate(pairwise(pts)):
            span = math.dist(a, b)
            if span > 1e-9 and walked + span >= last - 1e-9:
                u = ((here[0] - a[0]) * (b[0] - a[0]) + (here[1] - a[1]) * (b[1] - a[1])) / span
                s = min(max(u, last - walked, 0.0), span)
                at = (a[0] + (b[0] - a[0]) * s / span, a[1] + (b[1] - a[1]) * s / span)
                spots.append((math.dist(here, at), walked + s, i))
            walked += span
        if not spots:
            return [here]
        best = min(gap for gap, _, _ in spots)
        near = [spot for spot in spots if spot[0] <= best + SAME_GAP_M]
        gap, s, i = near[0]
        for spot in near[1:]:
            # 바로 이어지는 구간으로는 넘어간다(모퉁이를 막 지났을 때 뒤로 되돌아가지 않게)
            if spot[1] - s <= 2 * SAME_GAP_M and spot[0] <= gap:
                gap, s, i = spot
        job.pass_at = (job.goal_id, s)
        return [here, *pts[i + 1:]]

    def _pass_spare(self, m, pts, other) -> tuple:
        """(운반 로봇이 닿는 때 - 청소 로봇이 빠지는 때)의 가장 작은 값(s)과 설명. 모르면 -inf.

        그 로봇이 쥔 지점 모두와, 그 로봇의 띠 · 받은 길과 겹치는 자리 모두에서 잰다.
        """
        if other.phase in (DOCKING, AT_STATION):
            return -math.inf, "is docking"
        p, walk = self.params, self._pass_walk(m, pts)
        spots = []
        for n in self._pass_nodes(pts, other.name):
            q = self.site.node_pose(n)
            eta = self.eta_to_point(other.name, *q, p.clean_reach_m)
            if eta is None:
                return -math.inf, f"has no arrival time at {n}"
            spots.append((eta, self._pass_out_s(walk, q), n))
        ways, reach = self._pass_ways(other), p.clean_conflict_reach_m
        if p.clean_share:
            reach = max(reach, share_reach(p))
        # 겹치는 자리마다 청소 로봇이 그 자리를 지나는 때와, 운반 로봇이 그 둘레에 드는 때를 견준다
        for t, q in walk:
            if not any(_gap(q, way) <= reach for way in ways):
                continue
            eta = self.eta_to_point(other.name, *q, reach)
            if eta is None:
                return -math.inf, f"has no arrival time at ({q[0]:.2f}, {q[1]:.2f})"
            spots.append((eta, t, f"({q[0]:.2f}, {q[1]:.2f})"))
        if not spots:
            return math.inf, "is not on the way"
        eta, out, at = min(spots, key=lambda s: s[0] - s[1])
        return eta - out, f"comes in {eta:.1f} s, leaves {at} in {out:.1f} s"

    def _pass_ways(self, other) -> list:
        """운반 로봇이 곧 지날 길: 만남 띠와, 받은 구간의 굽은 점까지 이은 길(지금 자리부터)."""
        from .cleaning import _ahead
        route, band = other.route, self._clean_band(other)
        way = [] if route is None else _ahead(
            (other.x, other.y), list(route.edges[route.done:route.granted]), FAR_M)
        return [pts for pts in (band, way) if pts]

    def _pass_nodes(self, pts, name: str) -> list:
        """pts에서 clean_reach_m 안의 지점 가운데 name이 쥔 것."""
        made, reach = getattr(self.site, "front_only", frozenset()), self.params.clean_reach_m
        return [n for n in self.site.nodes if n not in made and self.grants.node_holder(n) == name
                and _gap(self.site.node_pose(n), pts) <= reach]

    def _pass_walk(self, m, pts) -> list:
        """pts를 따라 가는 (시각, 자리)들. 처음과 꺾는 곳에서 도는 시간을 넣는다."""
        speed, t, yaw = eta_speed(self.params, FOLLOW_PATH), 0.0, m.yaw
        out = [(0.0, tuple(pts[0]))]
        for a, b in pairwise(pts):
            if math.dist(a, b) <= SAME_GAP_M:
                # 아주 짧은 구간의 방향은 위치 흔들림이라 도는 시간에 넣지 않는다(돈 각은 다음 구간에서 센다)
                t += math.dist(a, b) / speed
                out.append((t, tuple(b)))
                continue
            face = heading(a, b)
            t, yaw = t + self._pass_turn_s(face - yaw), face
            out.append((t, tuple(a)))
            out += [(t + math.dist(a, q) / speed, tuple(q)) for q in sample(a, b, STEP_M)]
            t += math.dist(a, b) / speed
        return out

    def _pass_turn_s(self, angle: float) -> float:
        rps = self.params.nav_turn_rps
        return abs(math.remainder(angle, math.tau)) / rps if rps > 0 else 0.0

    def _pass_out_s(self, walk, q) -> float:
        """walk를 따라 가며 q의 clean_reach_m 밖으로 마지막에 나가는 때. 끝이 그 안이면 돌아서 온 길로 나가는 시간을 더한다."""
        reach, (end_s, end) = self.params.clean_reach_m, walk[-1]
        if math.dist(end, q) > reach:
            # 간격 사이로 스치는 것도 본다
            return next((t for (_, a), (t, b) in reversed(list(pairwise(walk)))
                         if point_segment_distance(q, a, b) <= reach), 0.0)
        before = next((at for _, at in reversed(walk) if math.dist(at, end) > 1e-9), None)
        fx, fy = end[0] - q[0], end[1] - q[1]
        left = reach - math.hypot(fx, fy)
        if before is not None:
            span = math.dist(before, end)
            half = (fx * (before[0] - end[0]) + fy * (before[1] - end[1])) / span
            left = math.sqrt(half * half + reach * reach - fx * fx - fy * fy) - half
        return end_s + self._pass_turn_s(math.pi) + left / eta_speed(self.params, FOLLOW_PATH)
