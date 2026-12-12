# ---- 청소 로봇 앞 띠 나눠 쓰기(clean_share): 넓은 곳 판정과 앞 띠 기하 ----
"""넓은 곳에서는 청소 로봇이 줄 위 바로 앞 띠만 쥐고, 운반 로봇은 그 옆으로 지나간다.

넓은 곳 판정은 지도 기하로만 한다: 다리의 모든 점에서 그 구간에 수직으로 잰 빈 폭(벽, 진열대,
keepout, 공유가 아닌 구역 사각형까지)이 clean_share_width_m 이상이어야 한다. 장애물(로봇, 카트)은
넣지 않는다. 설계 메모는 docs/clean_share_design_2026-12-13.md.
"""
from __future__ import annotations

import math
from itertools import pairwise

from fleet_core.fleet_map import SHARED
from fleet_core.fleet_map.geometry import point_segment_distance

SAMPLE_M = 0.02  # 다리 위 폭을 재는 간격
FAR_M = 10.0  # 아무것도 안 맞을 때의 거리(경기장보다 길게)


def solid_rects(site) -> tuple:
    """폭을 줄이는 사각형: 진열대(실물 · 시뮬), keepout, 공유가 아닌 구역(도크 · 급행)."""
    rects = [*site.shelves, *getattr(site, "sim_shelves", ()), *getattr(site, "keepout_extra", ())]
    for spec in site.zones.values():
        if spec.kind != SHARED:
            rects += list(spec.rects)
    return tuple(dict.fromkeys(tuple(float(v) for v in r) for r in rects))


def _ray(p, d, rects, bounds) -> float:
    """p에서 방향 d(단위 벡터)로 가다 처음 닿는 벽 또는 사각형까지 거리. 사각형 안에서 시작하면 0."""
    x0, y0, x1, y1 = bounds
    best = FAR_M
    for axis, lo, hi in ((0, x0, x1), (1, y0, y1)):
        if abs(d[axis]) > 1e-12:
            wall = hi if d[axis] > 0 else lo
            t = (wall - p[axis]) / d[axis]
            if t >= 0:
                best = min(best, t)
    for rx0, ry0, rx1, ry1 in rects:
        t_in, t_out = 0.0, FAR_M
        hit = True
        for axis, lo, hi in ((0, rx0, rx1), (1, ry0, ry1)):
            if abs(d[axis]) <= 1e-12:
                if not lo <= p[axis] <= hi:
                    hit = False
                    break
                continue
            a, b = (lo - p[axis]) / d[axis], (hi - p[axis]) / d[axis]
            if a > b:
                a, b = b, a
            t_in, t_out = max(t_in, a), min(t_out, b)
            if t_in > t_out:
                hit = False
                break
        if hit:
            best = min(best, t_in)
    return max(best, 0.0)


def span_across(p, a, b, rects, bounds) -> float:
    """구간 a→b에 수직인 방향으로 p의 양쪽 빈 거리 합."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return FAR_M
    nx, ny = -dy / length, dx / length
    return _ray(p, (nx, ny), rects, bounds) + _ray(p, (-nx, -ny), rects, bounds)


def narrowest(points, rects, bounds, step: float = SAMPLE_M) -> float:
    """꺾은선 위 점들(SAMPLE_M 간격, 끝점 포함)에서 잰 빈 폭의 최솟값."""
    best = FAR_M
    for a, b in pairwise(points):
        length = math.dist(a, b)
        if length <= 1e-9:
            continue
        n = max(1, math.ceil(length / step))
        for i in range(n + 1):
            t = i / n
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            best = min(best, span_across(p, a, b, rects, bounds))
    return best


def cut(points, length: float) -> list:
    """꺾은선을 첫 점부터 length만큼만 자른 것. 점이 하나면 그대로."""
    pts = [tuple(points[0])] if points else []
    left = length
    for a, b in pairwise(points):
        span = math.dist(a, b)
        if span <= 1e-12:
            continue
        if span >= left:
            t = left / span
            pts.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            return pts
        pts.append(tuple(b))
        left -= span
    return pts


def gap_to(p, pts) -> float:
    """점에서 꺾은선(점 하나도 된다)까지 거리."""
    if len(pts) == 1:
        return math.dist(p, pts[0])
    return min(point_segment_distance(p, a, b) for a, b in pairwise(pts))


def _seg_gap(a, b, c, d) -> float:
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def _cross(a, b, c, d) -> bool:
    def side(p, q, r) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (side(a, b, c) * side(a, b, d) < 0) and (side(c, d, a) * side(c, d, b) < 0)


def ways_gap(pts, band) -> float:
    """두 꺾은선(점 하나도 된다) 사이 가장 가까운 거리. 가로지르면 0."""
    if len(pts) < 2 or len(band) < 2:
        one, other = (pts, band) if len(pts) < 2 else (band, pts)
        return gap_to(one[0], other)
    best = FAR_M
    for a, b in pairwise(pts):
        for c, d in pairwise(band):
            if _cross(a, b, c, d):
                return 0.0
            best = min(best, _seg_gap(a, b, c, d))
    return best


def reach(params) -> float:
    """다른 로봇 중심이 앞 띠 중심선에서 이 안이면 그 몸이 띠에 든다(띠 반폭 + 몸 반 대각선)."""
    return params.clean_share_band_m / 2 + params.footprint_radius_m


# ---- 관제 믹스인: 넓은 곳 줄의 앞 띠, 앞 띠 지점 쥐기, 운반 로봇 길에서 막힌 곳 ----
class CleanShare:
    def _share_wide(self, points) -> bool:
        """다리 꺾은선의 모든 점에서 빈 폭이 clean_share_width_m 이상인가(다리마다 한 번 재고 기억한다)."""
        memo = self.__dict__.setdefault("_share_memo", {})
        key = tuple(points)
        if key not in memo:
            if len(memo) > 512:
                memo.clear()
            site = self.site
            memo[key] = (narrowest(key, solid_rects(site), site.bounds())
                         >= self.params.clean_share_width_m)
        return memo[key]

    def _share_leg(self, leg) -> bool:
        """clean_share가 켜졌고 넓은 곳만 지나는 줄 다리."""
        from .cleaning import LINE
        return (self.params.clean_share and leg is not None and leg.kind == LINE
                and len(leg.points) >= 2 and self._share_wide(leg.points))

    def _share_ahead(self, leg):
        """보낼 넓은 곳 줄 다리의 앞 띠 중심선(다리 첫 점부터 clean_share_ahead_m). 아니면 None."""
        if not self._share_leg(leg):
            return None
        return cut(leg.points, self.params.clean_share_ahead_m)

    def _share_band(self, m, job):
        """달리는 청소 로봇의 앞 띠 중심선(지금 자리부터 남은 줄을 따라 clean_share_ahead_m). 아니면 None."""
        if job.goal_id is None or not self._share_leg(job.leg):
            return None
        return cut(self._clean_rest(m, job), self.params.clean_share_ahead_m)

    def _share_nodes(self, pts) -> tuple:
        """앞 띠에서 clean_reach_m 안의 지도 지점(만든 도크 앞 자리는 뺀다, 다리 만들기와 같은 고르기)."""
        made = getattr(self.site, "front_only", frozenset())
        r = self.params.clean_reach_m
        return tuple(name for name in self.site.nodes
                     if name not in made and gap_to(self.site.node_pose(name), pts) <= r)

    def _share_extend(self, m, ahead) -> dict:
        """앞 띠가 새로 닿은 빈 지점을 쥔다. 남이 쥔 지점은 {쥔 로봇: 지점}으로 돌려준다(그 앞에서 선다)."""
        grants, held = self.grants, {}
        free = []
        for node in self._share_nodes(ahead):
            holder = grants.node_holder(node)
            if holder == m.name:
                continue
            if holder:
                held.setdefault(holder, node)
            else:
                free.append(node)
        if free:
            grants.force(m.name, [], free)
        return held

    def _share_bands(self) -> list:
        """지금 달리는 넓은 곳 줄의 앞 띠들: [(청소 로봇 이름, 띠 중심선)]."""
        out = []
        for name, job in self._cleaners.items():
            c = self._robots.get(name)
            if c is None:
                continue
            band = self._share_band(c, job)
            if band is not None:
                out.append((name, band))
        return out

    def _share_blocks(self, m, edges) -> tuple:
        """운반 로봇 m이 지금 자리에서 이 edge들을 따라 가면 지나는 앞 띠의 청소 로봇 이름들."""
        if not self.params.clean_share or m.name in self._cleaners or not edges:
            return ()
        way = [(m.x, m.y)]
        for edge in edges:
            for p in edge.points:
                if math.dist(way[-1], p) > 1e-9:
                    way.append(tuple(p))
        r = reach(self.params)
        return tuple(name for name, band in self._share_bands() if ways_gap(way, band) <= r)

    def _share_cost(self, m):
        """운반 로봇 길 값에 더할 함수: 지금 앞 띠를 지나는 edge는 다 찬 공유 구역처럼 기다림을 더한다."""
        if not self.params.clean_share or m.name in self._cleaners:
            return None
        bands = [band for _, band in self._share_bands()]
        if not bands:
            return None
        r = reach(self.params)

        def extra(edge, wait_s: float) -> float:
            pts = [tuple(p) for p in edge.points]
            return wait_s if any(ways_gap(pts, band) <= r for band in bands) else 0.0
        return extra
