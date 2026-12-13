# ---- 청소 줄 위 장애물 피하기(clean_avoid): 청소 로봇 Nav2 전역 비용 지도의 치명 칸으로 본다 ----
# 장애물의 크기 · 종류는 미리 정하지 않는다. 비용 지도에 치명 칸으로 찍힌 곳만 막힌 곳으로 본다.
# 청소 계획이 몸 중심이 설 수 있다고 본 바닥 칸(청소 격자 빈칸) 위의 치명 칸만 새 장애물로 보고,
# 그 밖(진열대 · 벽 · 금지 구역 둘레, 그 안에 선 정거장 같은 물체)은 이미 아는 것이라 뺀다.
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from itertools import pairwise

from fleet_core.common.commands import PlanPathCmd
from fleet_core.coverage import FOOTPRINT, rounded
from fleet_core.fleet_map.fleet_map import TURN_RADIUS_M
from fleet_core.fleet_map.geometry import point_rect_distance, segment_rect_distance
from fleet_core.fleet_map.keepout import keepout_rects

# ---- clean_avoid_path_check: planner가 준 길 위에 몸을 놓아 보는 간격 ----
PATH_STEP_M = 0.01  # 길을 따라 이 간격으로 걷는다(전역 비용 지도 칸 2.5 cm보다 잘게)
TURN_STEP_RAD = math.radians(5)  # 처음 · 끝 제자리 돌기를 이 간격으로 본다(뒤 모서리 0.0845 m에서 7 mm)
BODY_REACH_M = max(math.hypot(x, y) for x, y in FOOTPRINT)  # 몸 중심에서 가장 먼 꼭짓점(뒤 모서리 0.0845)
# 이웃한 두 표본 사이에서 몸 위 점이 움직이는 거리의 반(곧은 걸음 1 cm, 제자리 돌기 5°에서 가장 먼 꼭짓점의 호).
# 표본마다 여유에 이만큼 더해 보면 표본 사이 어디서도 여유가 지켜진다(틈은 점 위치에 대해 1-립시츠)
SAMPLE_SLACK_M = max(PATH_STEP_M, BODY_REACH_M * TURN_STEP_RAD) / 2
PLAN_ANSWER_USE_S = 1.0  # 받은 답은 이 안에 써야 한다(보류 등으로 늦게 쓰면 건너뛴다)
PLAN_MOVED_M = 0.02  # 물은 때보다 이만큼 넘게 움직였으면 답을 쓰지 않는다
PLAN_TURNED_RAD = math.radians(5)


# ---- 치명 칸만 담은 비용 지도: 칸 번호 j * width + i ----
@dataclass(frozen=True)
class LethalMap:
    res: float
    ox: float
    oy: float
    width: int
    height: int
    cells: frozenset
    at: float = 0.0

    @classmethod
    def from_runs(cls, res, ox, oy, width, height, runs, at: float = 0.0) -> LethalMap:
        """runs: [(첫 칸 번호, 칸 수), ...]. 줄 단위로 이어진 칸을 짧게 넘기려고 쓴다."""
        cells = set()
        for start, count in runs:
            cells.update(range(int(start), int(start) + int(count)))
        return cls(float(res), float(ox), float(oy), int(width), int(height), frozenset(cells),
                   at)

    def centre(self, index: int) -> tuple:
        j, i = divmod(index, self.width)
        return (self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res)

    def inside(self, p) -> bool:
        return (self.ox <= p[0] < self.ox + self.width * self.res
                and self.oy <= p[1] < self.oy + self.height * self.res)

    def near(self, p, reach: float) -> list:
        """p에서 칸 중심까지 reach + 칸 반 안인 치명 칸 중심들."""
        res = self.res
        span = int(math.ceil(reach / res)) + 1
        ci, cj = math.floor((p[0] - self.ox) / res), math.floor((p[1] - self.oy) / res)
        out = []
        for j in range(max(0, cj - span), min(self.height, cj + span + 1)):
            for i in range(max(0, ci - span), min(self.width, ci + span + 1)):
                index = j * self.width + i
                if index in self.cells:
                    c = self.centre(index)
                    if math.dist(c, p) <= reach + res / 2:
                        out.append(c)
        return out


# ---- 바닥(청소 격자 빈칸) 위의 치명 칸 ----
def unknown_lethal(lmap: LethalMap, p, reach: float, floor, skip=()) -> tuple | None:
    """p에서 reach 안의 치명 칸 가운데 floor(칸 중심)가 참인 것 하나(가장 가까운 것). skip: (점, 거리)는 뺀다."""
    best = None
    for c in lmap.near(p, reach):
        if not floor(c):
            continue
        if any(math.dist(c, q) <= r for q, r in skip):
            continue
        d = math.dist(c, p)
        if best is None or d < best[0]:
            best = (d, c)
    return best[1] if best else None


# ---- 꺾은선을 따라 걷기: (지나온 거리, 점) ----
def walk(pts, start: float, end: float, step: float):
    """꺾은선 pts에서 길이 start부터 end까지 step 간격의 점들(끝점 포함)."""
    seg_from, out = 0.0, []
    s = start
    for a, b in zip(pts, pts[1:], strict=False):
        span = math.dist(a, b)
        while span > 1e-9 and s <= min(seg_from + span, end) + 1e-9:
            t = (s - seg_from) / span
            out.append((s, (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)))
            s += step
        seg_from += span
        if s > end + 1e-9:
            break
    return out


def project(pts, q) -> float:
    """q를 꺾은선 pts에 내린 가장 가까운 자리까지의 길이."""
    best, seg_from = None, 0.0
    for a, b in zip(pts, pts[1:], strict=False):
        dx, dy = b[0] - a[0], b[1] - a[1]
        span2 = dx * dx + dy * dy
        t = 0.0 if span2 <= 1e-12 else ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / span2
        t = min(max(t, 0.0), 1.0)
        foot = (a[0] + t * dx, a[1] + t * dy)
        d = math.dist(foot, q)
        if best is None or d < best[0] - 1e-9:
            best = (d, seg_from + t * math.sqrt(span2))
        seg_from += math.sqrt(span2)
    return best[1] if best else 0.0


def length(pts) -> float:
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:], strict=False))


# ---- clean_avoid_path_check: 길 위 자세마다 몸 다각형 + 여유가 금지 사각형 · 치명 칸에 닿는지 ----
# 몸 다각형은 Nav2 local costmap 발자국(pode_nav_config nav2_params.yaml local_costmap.footprint = coverage.FOOTPRINT,
# base_footprint 틀, 앞 0.040 · 뒤 0.076 · 반폭 0.056). FollowPath 충돌 검사가 쓰는 몸이고, 시뮬도 같은 파일을 쓴다.
# 전역 비용 지도 발자국(0.112 m 정사각형 + padding 0.01)은 NavFn이 inscribed 반지름으로만 써서 몸 모양으로 쓰지 않는다.
def _turn(yaw0: float, yaw1: float) -> list:
    """yaw0에서 yaw1로 짧은 쪽으로 도는 방향들(끝 포함, 처음 뺌)."""
    d = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
    n = math.ceil(abs(d) / TURN_STEP_RAD)
    return [yaw0 + d * i / n for i in range(1, n + 1)]


def path_poses(pts, yaw0: float, yaw1: float) -> list:
    """꺾은선 pts를 따라가는 자세 (x, y, yaw): 처음 yaw0에서 첫 방향으로 제자리 돌기, 선분마다 그 방향으로
    PATH_STEP_M 간격, 끝에서 yaw1로 제자리 돌기. 길이 0인 선분은 건너뛴다."""
    x, y = pts[0]
    out, yaw = [(x, y, yaw0)], yaw0
    for a, b in pairwise(pts):
        span = math.dist(a, b)
        if span <= 1e-6:
            continue
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0], a[1], t) for t in _turn(yaw, heading)]
        yaw = heading
        n = math.ceil(span / PATH_STEP_M)
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, yaw)
                for i in range(1, n + 1)]
    end = out[-1]
    return out + [(end[0], end[1], t) for t in _turn(yaw, yaw1)]


def body_at(x: float, y: float, yaw: float) -> list:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in FOOTPRINT]


def _inside(q, poly) -> bool:
    hit = False
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1], strict=True):
        if (ay > q[1]) != (by > q[1]) and q[0] < ax + (q[1] - ay) * (bx - ax) / (by - ay):
            hit = not hit
    return hit


def body_rect_gap(poly, rect) -> float:
    """몸 다각형과 사각형 사이 거리. 겹치면(변이 만나거나 하나가 다른 것 안이면) 0."""
    x0, y0, x1, y1 = rect
    if _inside(((x0 + x1) / 2, (y0 + y1) / 2), poly):
        return 0.0
    return min(segment_rect_distance(a, b, rect)
               for a, b in zip(poly, poly[1:] + poly[:1], strict=True))


def driven_path(pts) -> list:
    """로봇(pode_fsm)이 실제로 따라갈 길: 받은 꺾은선의 모서리를 turn_radius_m(0.10)으로 둥글게 깎은 것
    (pode_fsm geometry.joined_rest와 같은 계산, fleet_core.coverage.rounded)."""
    return rounded(pts, TURN_RADIUS_M)


def path_touch(poses, rects, lmap, margin: float) -> str:
    """자세들 가운데 몸 + margin이 rects(금지 사각형)나 lmap 치명 칸(칸 사각형)에 닿는 첫 것의 까닭, 없으면 "".
    표본 사이 움직임(SAMPLE_SLACK_M)만큼 더 엄하게 본다."""
    margin = margin + SAMPLE_SLACK_M
    reach = BODY_REACH_M + margin
    for x, y, yaw in poses:
        poly = None
        for rect in rects:
            if point_rect_distance(rect, x, y) > reach:
                continue
            poly = poly or body_at(x, y, yaw)
            if body_rect_gap(poly, rect) <= margin + 1e-9:
                return f"the planned path touches the keepout {rect} at ({x:.3f}, {y:.3f})"
        if lmap is None:
            continue
        half = lmap.res / 2
        for c in lmap.near((x, y), reach + half):
            poly = poly or body_at(x, y, yaw)
            cell = (c[0] - half, c[1] - half, c[0] + half, c[1] + half)
            if body_rect_gap(poly, cell) <= margin + 1e-9:
                return (f"the planned path touches a lethal cell at ({c[0]:.3f}, {c[1]:.3f}) "
                        f"at ({x:.3f}, {y:.3f})")
    return ""


# ---- 길을 묻고 기다리는 돌아가는 다리 하나 ----
@dataclass
class AvoidPlan:
    line: int
    s0: float
    s_back: float
    start: tuple
    back: tuple
    yaw: float
    nodes: tuple  # 띠 안 지도 지점(쥐기 규칙 그대로)
    why: str
    ask_by: float  # 이때까지 묻지 못하면(취소 정착 전 · 다른 goal) 건너뛴다
    plan_id: int | None = None  # 물은 뒤에 정한다
    deadline: float | None = None  # 답을 기다리는 상한(물은 때 + clean_avoid_path_timeout_s)
    pose: tuple | None = None  # 물을 때 자세 (x, y, yaw)
    answer: tuple | None = None  # (점들, 까닭)
    answered_at: float | None = None


# ---- 청소 실행부(Cleaning)에 섞는 믹스인: 멈춤, 너머 빈자리로 돌아가기, 건너뛴 구간, 바퀴 끝 다시 시도 ----
class CleanAvoid:
    def on_costmap(self, robot, lmap: LethalMap) -> None:
        """청소 로봇의 전역 비용 지도(치명 칸만)를 받는다."""
        self.__dict__.setdefault("_avoid_maps", {})[robot] = lmap

    def _avoid_map(self, m) -> LethalMap | None:
        if not self.params.clean_avoid or m.name not in self._cleaners:
            return None
        lmap = self.__dict__.get("_avoid_maps", {}).get(m.name)
        if lmap is None or self._clock() - lmap.at > self.params.clean_avoid_map_age_s:
            return None
        return lmap

    def _avoid_robots(self, m) -> list:
        """다른 로봇 둘레(near_m)의 칸은 뺀다: 로봇끼리는 교통 규칙(양보 · 비켜 서기)이 맡는다."""
        return [((o.x, o.y), self.params.near_m) for o in self._robots.values()
                if o is not m and o.placed]

    def _avoid_floor(self, c) -> bool:
        plan = self._clean_plan
        cell = plan.grid.cell(c)
        return cell is not None and bool(plan.free[cell[1], cell[0]])

    def _avoid_lethal(self, m, lmap, q, reach, robots=True):
        return unknown_lethal(lmap, q, reach, self._avoid_floor,
                              self._avoid_robots(m) if robots else ())

    def _avoid_point(self, seg, s) -> tuple:
        a, u, _ = self._axis(seg)
        return (a[0] + u[0] * s, a[1] + u[1] * s)

    # ---- 줄 · 집 다리를 달리는 동안: 앞 몸 자리에 지도에 없는 치명 칸이 보이면 멈춘다 ----
    def _avoid_watch(self, m, job, now: float) -> bool:
        from .cleaning import BACK, LINE
        leg = job.leg
        if (leg is None or job.goal_id is None or job.arrival_by is not None
                or leg.kind not in (LINE, BACK)):
            return False
        lmap = self._avoid_map(m)
        if lmap is None:
            return False
        p, pts = self.params, list(leg.points)
        if len(pts) < 2:
            return False
        here = project(pts, (m.x, m.y))
        end = min(here + p.clean_avoid_look_m, length(pts))
        hit = None
        for _, q in walk(pts, here, end, self._clean_plan.grid.res):
            hit = self._avoid_lethal(m, lmap, q, p.footprint_radius_m)
            if hit is not None:
                break
        if hit is None:
            return False
        self._clean_cancel(m, job)
        job.leg = None
        where = f"lethal ahead at ({hit[0]:.3f}, {hit[1]:.3f}), stops at ({m.x:.3f}, {m.y:.3f})"
        if leg.kind == BACK:
            # 집 다리: 출발점까지 Nav2 goal로 돌아가는 지금 흐름(back_nav)으로 넘긴다
            job.back_nav = True
            m.retry_at = now + p.clean_retry_s
            self._event("INFO", "CLEAN_AVOID_STOP", f"back to {leg.target}: {where}, "
                        "goes on by a Nav2 goal", m.name)
            return True
        self._event("INFO", "CLEAN_AVOID_STOP", f"line {self._avoid_line_no(job, leg.line)}: "
                    f"{where}", m.name)
        self._avoid_after_stop(m, job, leg.line, hit, "lethal ahead", lmap)
        return True

    # ---- 줄에서 BLOCKED로 섰을 때(비용 지도가 늦었을 때 등): 켬이고 지도가 있으면 같은 처리 ----
    def _avoid_blocked(self, m, job, k: int, why: str) -> bool:
        lmap = self._avoid_map(m)
        if lmap is None:
            return False
        a, u, span = self._axis(job.segs[k])
        s = min(max(self._along(a, u, (m.x, m.y)), 0.0), span)
        hit = None
        for _, q in walk([a, (a[0] + u[0] * span, a[1] + u[1] * span)], s,
                         min(s + self.params.clean_block_look_m, span), self._clean_plan.grid.res):
            hit = self._avoid_lethal(m, lmap, q, self.params.footprint_radius_m)
            if hit is not None:
                break
        if hit is None:
            seen = m.report.obstacle
            hit = tuple(seen[:2]) if seen else self._avoid_point(job.segs[k],
                                                                 s + self.params.clean_block_look_m)
        self._avoid_after_stop(m, job, k, hit, why, lmap)
        return True

    def _avoid_after_stop(self, m, job, k: int, hit, why: str, lmap) -> None:
        p = self.params
        if k in job.avoid_retry:
            # 바퀴 끝 다시 시도에서 또 막히면 돌아가지 않고 그 구간을 포기한다
            self._avoid_give_up(m, job, k, why)
            return
        a, u, span = self._axis(job.segs[k])
        here = self._along(a, u, (m.x, m.y))
        off = abs((m.x - a[0]) * u[1] - (m.y - a[1]) * u[0])
        on_line = off <= p.arrival_tolerance_m / 2 and here >= -p.arrival_tolerance_m / 2
        s0 = min(max(here, 0.0), span) if on_line else 0.0
        # 막힌 칸이 줄 몸 자리 안이면 그 칸이 줄에 내린 자리부터(줄에 닿기 전에 막혔어도) 빈자리를 찾는다.
        # 줄 밖 길(줄 시작까지 가는 길)에서만 막혔으면 줄 시작부터 찾는다.
        side = abs((hit[0] - a[0]) * u[1] - (hit[1] - a[1]) * u[0])
        on_body = side <= p.footprint_radius_m + self._clean_plan.grid.res
        s_from = max(min(self._along(a, u, hit), span), s0) if on_line or on_body else 0.0
        s_back = self._avoid_free(m, lmap, job.segs[k], s_from)
        if s_back is None:
            self._avoid_gap(m, job, k, s0, span, "no free spot beyond")
            self._avoid_drop(m, job, k, s0)
            return
        self._avoid_go(m, job, k, s0, s_back, hit, why)

    def _avoid_free(self, m, lmap, seg, s_from: float):
        """줄 위 s_from부터 끝까지 칸 간격으로 걸으며 청소 격자 빈칸이고 몸 + 여유 안에 치명 칸이 없는 첫 자리."""
        plan, p = self._clean_plan, self.params
        a, u, span = self._axis(seg)
        reach = p.footprint_radius_m + p.clean_avoid_margin_m
        for s, q in walk([a, (a[0] + u[0] * span, a[1] + u[1] * span)], s_from, span,
                         plan.grid.res):
            cell = plan.grid.cell(q)
            if cell is None or not plan.free[cell[1], cell[0]]:
                continue
            # 비용 지도가 덮지 않는 곳은 비었는지 모른다: 몸 + 여유 원이 통째로 지도 안이어야 한다
            if not (lmap.inside((q[0] - reach, q[1] - reach))
                    and lmap.inside((q[0] + reach, q[1] + reach))):
                continue
            if self._avoid_lethal(m, lmap, q, reach, robots=False) is None:
                return s
        return None

    def _avoid_go(self, m, job, k: int, s0: float, s_back: float, hit, why: str) -> None:
        from .cleaning import DETOUR, Detour, _path_gap
        p = self.params
        seg = job.segs[k]
        a, u, _ = self._axis(seg)
        start, back = self._avoid_point(seg, s0), self._avoid_point(seg, s_back)
        leg = self._leg(DETOUR, f"clean_detour_{k}", [(m.x, m.y), back], math.atan2(u[1], u[0]),
                        k)
        half = p.footprint_radius_m + p.clean_detour_margin_m / 2
        strip = [(m.x, m.y), start, back]
        # 띠 안 지도 지점 쥐기는 다른 우회와 같은 반폭(쥐기 규칙 그대로)
        leg = replace(leg, nodes=tuple(dict.fromkeys(
            (*leg.nodes, *(name for name in self.site.nodes
                           if _path_gap(self.site.node_pose(name), strip) <= half)))))
        if p.clean_avoid_path_check:
            # 곧은 띠 대신 planner가 짠 길로 본다: 묻고, 답이 올 때까지 선 자리에 선다(_avoid_plan_step)
            self._avoid_plan_ask(m, job, k, s0, s_back, start, back, leg, why)
            return
        # 금지 구역 띠 검사만 이 다리 전용 반폭(0이면 위 half와 같다)
        refusal = self._strip_refusal(strip, p.clean_avoid_detour_half_m or half)
        if not refusal:
            leg, refusal = self._clean_admit(m, leg)
        if refusal:
            self._avoid_gap(m, job, k, s0, self._axis(seg)[2], f"the go-around leg is refused: "
                            f"{refusal}")
            self._avoid_drop(m, job, k, s0)
            return
        job.detour = Detour(k, start, back, s0, s_back, 0, [(m.x, m.y)], avoid=True)
        self._event("INFO", "CLEAN_AVOID_AROUND", f"line {self._avoid_line_no(job, k)}: goes "
                    f"around to ({back[0]:.3f}, {back[1]:.3f}), skips ({start[0]:.3f}, "
                    f"{start[1]:.3f})-({back[0]:.3f}, {back[1]:.3f})", m.name)
        self._clean_send(m, job, leg)

    # ---- clean_avoid_path_check: planner에 길을 묻고(PlanPathCmd) 답을 기다린다 ----
    def _avoid_plan_ask(self, m, job, k, s0, s_back, start, back, leg, why) -> None:
        """묻기를 걸어 둔다. 줄 goal을 방금 거뒀으므로 로봇이 서도록 취소 정착(settle_until)이 지난 뒤에 묻는다
        (_avoid_plan_step). 정착 + 답 상한 안에 묻지 못하면 건너뛴다."""
        p = self.params
        job.avoid_plan = AvoidPlan(k, s0, s_back, start, back, leg.end_yaw, leg.nodes, why,
                                   self._clock() + p.arrival_settle_s + p.clean_avoid_path_timeout_s)

    def _avoid_plan_send(self, m, job, ask, now: float) -> None:
        p = self.params
        ask.plan_id = self._next_goal_id()
        ask.deadline = now + p.clean_avoid_path_timeout_s
        ask.pose = (m.x, m.y, m.yaw)
        self._out.append(PlanPathCmd(m.name, ask.plan_id, ask.back[0], ask.back[1], ask.yaw))
        self._event("INFO", "CLEAN_AVOID_PLAN", f"line {self._avoid_line_no(job, ask.line)}: asks the "
                    f"planner for a path to ({ask.back[0]:.3f}, {ask.back[1]:.3f}), stands still up to "
                    f"{p.clean_avoid_path_timeout_s:g} s", m.name)

    def on_plan_path(self, robot, plan_id, points, reason: str = "") -> None:
        """planner 답(빈 points는 길 없음). 기다리는 요청의 답만 담아 두고 다음 걸음(_avoid_plan_step)에 쓴다.
        시간 상한을 넘겨 온 답은 버린다(그 걸음에 건너뛴다)."""
        job = getattr(self, "_cleaners", {}).get(robot)
        ask = job.avoid_plan if job is not None else None
        if ask is None or ask.plan_id is None or ask.plan_id != plan_id or ask.answer is not None:
            return
        now = self._clock()
        if now > ask.deadline:
            return
        ask.answer, ask.answered_at = (list(points), reason), now

    def _avoid_plan_stale(self, m, ask, now: float) -> str:
        """받은 답을 지금 써도 되는지. 늦게 쓰거나(보류 등) 물은 뒤 움직였으면 까닭."""
        if now - ask.answered_at > PLAN_ANSWER_USE_S:
            return f"the planner answer is stale ({now - ask.answered_at:.1f} s old)"
        x, y, yaw = ask.pose
        turned = abs(math.atan2(math.sin(m.yaw - yaw), math.cos(m.yaw - yaw)))
        if math.dist((m.x, m.y), (x, y)) > PLAN_MOVED_M or turned > PLAN_TURNED_RAD:
            return "the planner answer is stale (the cleaner moved after asking)"
        return ""

    def _avoid_plan_step(self, m, job, now: float, hold: bool = False) -> None:
        """묻기 전이면 정착을 기다려 묻고, 물은 뒤면 답이 왔거나 시간이 지났을 때 검사해 보내거나 건너뛴다.
        아니면 그대로 선다. hold(만남 감시가 비키는 중)면 묻지도 답을 쓰지도 않지만 상한은 센다."""
        from .cleaning import DETOUR, Detour
        ask, p = job.avoid_plan, self.params
        if ask.plan_id is None:
            if now > ask.ask_by:  # 상한이 먼저다: 지난 뒤에 조건이 맞아도 묻지 않는다
                job.avoid_plan = None
                self._avoid_plan_skip(m, job, ask, "the go-around leg is refused: the cleaner did not "
                                      "settle to ask the planner")
            elif not hold and m.goal is None and not m.mode_wait and now >= m.settle_until:
                self._avoid_plan_send(m, job, ask, now)
            return
        if ask.answer is None and now <= ask.deadline:
            return
        if ((hold or m.mode_wait) and ask.answer is not None
                and now - ask.answered_at <= PLAN_ANSWER_USE_S):
            return  # 비키는 중 · 모드가 맞기 전에는 보내지 않는다. 상한 안에 풀리지 않으면 늦은 답으로 건너뛴다
        job.avoid_plan = None
        points, reason = ask.answer or (None, "")
        lmap = self._avoid_map(m)
        if points is None:
            refusal = f"the planner did not answer in {p.clean_avoid_path_timeout_s:g} s"
        elif not points:
            refusal = f"the planner gave no path ({reason or 'failed'})"
        elif (stale := self._avoid_plan_stale(m, ask, now)):
            refusal = stale
        elif lmap is None:
            refusal = "no fresh costmap to check the planned path"
        else:
            pts = [(m.x, m.y), *points]
            # 로봇이 실제로 따라갈 길(모서리를 둥글게 깎은 것)로 본다
            refusal = path_touch(path_poses(driven_path(pts), m.yaw, ask.yaw),
                                 keepout_rects(self.site, 0.0), lmap, p.clean_avoid_path_margin_m)
        if not refusal:
            leg = self._leg(DETOUR, f"clean_detour_{ask.line}", pts, ask.yaw, ask.line)
            # 쥐기는 길 둘레 지점(clean_reach_m)에 곧은 띠 안 지점을 더한 것(줄이지 않는다)
            leg = replace(leg, nodes=tuple(dict.fromkeys((*leg.nodes, *ask.nodes))), follow=True)
            leg, refusal = self._clean_admit(m, leg)
        if refusal:
            self._avoid_plan_skip(m, job, ask, f"the go-around leg is refused: {refusal}")
            return
        job.detour = Detour(ask.line, ask.start, ask.back, ask.s0, ask.s_back, 0, [(m.x, m.y)],
                             avoid=True)
        self._event("INFO", "CLEAN_AVOID_AROUND", f"line {self._avoid_line_no(job, ask.line)}: "
                    f"goes around to ({ask.back[0]:.3f}, {ask.back[1]:.3f}) along the planned path "
                    f"({len(leg.points)} points), skips ({ask.start[0]:.3f}, {ask.start[1]:.3f})-"
                    f"({ask.back[0]:.3f}, {ask.back[1]:.3f})", m.name)
        self._clean_send(m, job, leg)

    def _avoid_plan_skip(self, m, job, ask, why: str) -> None:
        """묻던 다리를 못 보내면 지금 거절과 같이 남은 줄을 건너뛰고 바퀴 끝에 다시 본다."""
        span = self._axis(job.segs[ask.line])[2]
        self._avoid_gap(m, job, ask.line, ask.s0, span, why)
        self._avoid_drop(m, job, ask.line, ask.s0)

    # ---- 돌아가는 다리가 실패하거나(결과 · BLOCKED) 거절되면 그 줄의 남은 부분을 건너뛴다 ----
    def _avoid_failed(self, m, job, leg, why: str) -> bool:
        from .cleaning import DETOUR, LINE
        d = job.detour
        if leg.kind == DETOUR and d is not None and d.avoid:
            job.detour = None
            self._event("WARN", "CLEAN_DETOUR_FAILED", f"line {self._avoid_line_no(job, d.line)}: "
                        f"{why}", m.name)
            span = self._axis(job.segs[d.line])[2]
            self._avoid_gap(m, job, d.line, d.s0, span, f"the go-around leg failed ({why})")
            self._avoid_drop(m, job, d.line, d.s0)
            return True
        if leg.kind == LINE and leg.line in job.avoid_retry:
            self._avoid_give_up(m, job, leg.line, why)
            return True
        return False

    def _avoid_drop(self, m, job, k: int, s0: float) -> None:
        """줄 k의 남은 부분을 내려놓는다. 이미 닦은 앞부분(시작~s0)은 끝낸 줄로 센다."""
        if k in job.queue:
            job.queue.remove(k)
        if k in job.waiting:
            job.waiting.remove(k)
        if s0 >= self._clean_plan.grid.res:
            a = job.segs[k][0]
            job.segs[k] = (a, self._avoid_point(job.segs[k], s0))
            job.done.append(k)

    def _avoid_gap(self, m, job, k: int, s0: float, s1: float, why: str) -> None:
        if s1 - s0 < self._clean_plan.grid.res:
            return
        seg = job.segs[k]
        self._avoid_note(m, job, k, self._avoid_point(seg, s0), self._avoid_point(seg, s1), why)

    def _avoid_note(self, m, job, k: int, p0, p1, why: str) -> None:
        line = self._avoid_line_no(job, k)
        job.avoid_gaps.append((line, p0, p1))
        self._event("INFO", "CLEAN_AVOID_GAP", f"line {line} ({p0[0]:.3f}, {p0[1]:.3f})-"
                    f"({p1[0]:.3f}, {p1[1]:.3f}), {math.dist(p0, p1):.2f} m: {why}, retries at "
                    "the end of the lap", m.name)

    def _avoid_note_gaps(self, m, job, k: int, d) -> None:
        """돌아간 뒤: 건너뛴 구간 가운데 덜 닦인 곳을 바퀴 끝 다시 시도 구간으로 남긴다."""
        if d.s_back <= d.s0:
            return
        for p0, p1 in self._uncovered(job.segs[k], d):
            if math.dist(p0, p1) >= self._clean_plan.grid.res:
                self._avoid_note(m, job, k, p0, p1, "went around it")

    def _avoid_give_up(self, m, job, k: int, why: str) -> None:
        line, p0, p1 = job.avoid_retry[k]
        a, u, span = self._axis(job.segs[k])
        here = self._along(a, u, (m.x, m.y))
        off = abs((m.x - a[0]) * u[1] - (m.y - a[1]) * u[0])
        on_line = (off <= self.params.arrival_tolerance_m / 2
                   and here >= -self.params.arrival_tolerance_m / 2)
        s = min(max(here, 0.0), span) if on_line else 0.0
        # 사건의 구간은 기록된 구간 그대로(GAP · RETRY와 짝을 맞춘다). 앞부분을 닦았으면 어디까지인지 덧붙인다.
        done = ""
        if s >= self._clean_plan.grid.res:
            q = self._avoid_point(job.segs[k], s)
            done = f", cleaned up to ({q[0]:.3f}, {q[1]:.3f})"
        self._event("WARN", "CLEAN_SKIPPED", f"line {line} ({p0[0]:.3f}, {p0[1]:.3f})-"
                    f"({p1[0]:.3f}, {p1[1]:.3f}): {why}{done}", m.name)
        self._avoid_drop(m, job, k, s)

    def _avoid_line_no(self, job, k: int) -> int:
        """바퀴 끝 다시 시도 줄은 원래 줄 번호로 적는다."""
        return job.avoid_retry[k][0] if k in job.avoid_retry else k

    # ---- 바퀴 끝(줄과 가장자리를 다 쓴 뒤): 건너뛴 구간을 짧은 줄로 한 번씩 다시 보낸다 ----
    def _avoid_retry_start(self, m, job) -> bool:
        if (not self.params.clean_avoid or not job.avoid_gaps or job.avoid_retried
                or job.homing):
            return False
        job.avoid_retried = True
        gaps, job.avoid_gaps = job.avoid_gaps, []
        for line, p0, p1 in gaps:
            k = len(job.segs)
            job.segs.append((p0, p1))
            job.avoid_retry[k] = (line, p0, p1)
            job.queue.append(k)
            self._event("INFO", "CLEAN_AVOID_RETRY", f"line {line} ({p0[0]:.3f}, {p0[1]:.3f})-"
                        f"({p1[0]:.3f}, {p1[1]:.3f}): tries again at the end of the lap", m.name)
        return True

    def _avoid_retry_refused(self, m, job, k: int, why: str) -> bool:
        """다시 시도 줄이 미루기 상한을 넘겨 포기되면 CLEAN_SKIPPED로도 남긴다."""
        if k not in job.avoid_retry:
            return False
        line, p0, p1 = job.avoid_retry[k]
        # 다시 시도는 한 번뿐: 미루기 상한의 건너뜀 목록(다음 바퀴로 넘김)에 남기지 않는다
        if k in job.skipped:
            job.skipped.remove(k)
        self._event("WARN", "CLEAN_SKIPPED", f"line {line} ({p0[0]:.3f}, {p0[1]:.3f})-"
                    f"({p1[0]:.3f}, {p1[1]:.3f}): {why}", m.name)
        return True

    def _avoid_reset(self, job) -> None:
        job.avoid_gaps, job.avoid_retried, job.avoid_retry = [], False, {}
        job.avoid_plan = None
