# ---- 사람 모형 · 카트 앞에서 먼저 서고, 기다리고, 우회하는 믹스인 ----
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from pode_fsm.commands import CancelNav, SendPath
from pode_fsm.geometry import Point, Polyline, Pose, poses_along
from pode_fsm.nav_goal import NavGoal
from pode_fsm.person_watch import (
    CART,
    COSTMAP,
    PERSON,
    PersonParams,
    Rect,
    Seen,
    along_on,
    detour_problem,
    zones_on,
)
from pode_fsm.records import Move
from pode_fsm.recovery import Obstacle
from pode_fsm.results import TIMEOUT

END_STEP_M = 0.05  # 라이다 물체 끝을 찾는 간격(코스트맵 검사 수를 줄인다)
LIDAR_NEAR_M = 0.15  # PERSON_LIDAR: 사람 마지막 자리에서 이 안의 검사 점을 센다
LIDAR_LOG_S = 0.5  # PERSON_LIDAR: 결과가 같으면 이보다 자주 남기지 않는다

# ---- 서 있는 단계 ----
WAIT = "wait"  # 서서 본다(기다림, 우회 실패 뒤도 여기)
PLAN = "plan"  # 우회 길을 물었다
DETOUR = "detour"  # 우회 길을 달린다


def _first_person(ways) -> Point | None:
    """길 위 물체 [(along, Seen)] 가운데 처음 만나는 사람의 자리(없으면 None)."""
    for _, d in ways:
        if d.kind == PERSON:
            return (d.x, d.y)
    return None


@dataclass(frozen=True)
class PlanPath:
    seq: int
    start: Pose
    goal: Pose


@dataclass
class Hold:
    kind: str
    since: float
    point: Point
    ref: Polyline  # 선 자리부터의 원래 길(서는 동안 고정)
    seen_at: float
    next_try: float
    phase: str = WAIT
    seq: int = 0
    asked_at: float = 0.0
    tries: int = 0
    goal: Point = (0.0, 0.0)
    goal_yaw: float = 0.0
    rects: tuple[Rect, ...] = ()
    detour: Polyline | None = None
    settled: bool = False  # 멈춘 Nav2 동작이 답하고 로봇이 섰다
    stop_at: float = 0.0  # 마지막으로 Nav2 동작을 멈춘 시각
    corridor: float = 0.0  # 선 때 폭: 카트로 선 동안 이 안의 사람을 보면 사람 기다림으로 올린다
    off_mark: tuple[float, float] | None = None  # (시각, 다시 갈 길에서 옆 거리): 멀어지는지 재는 기준
    leaving: bool = False  # 이 서기 동안 사람이 길에서 멀어지는 것을 비전으로 보았다
    deferred: bool = False  # 멀어지는 사람이라 우회 물음을 미뤘다(로그 한 번)
    straight: Polyline | None = None  # resume_straight: 선 때 자리 → 선 때 다리 목표(nav_goal만)
    saw_person: bool = False  # 이 서기 동안 비전이 길 위 사람을 보았다
    lidar_said: tuple[float, str] | None = None  # 마지막 PERSON_LIDAR (시각, 결과)
    vision_at: Point | None = None  # 비전이 마지막으로 본 사람 자리(카트 · 라이다 추정으로 덮지 않음)


class PersonMoves:
    def _person_init(self, params: PersonParams | None) -> None:
        self.pp = params or PersonParams()
        self._hold: Hold | None = None
        self._vision: tuple[float, tuple[Seen, ...], bool] | None = None
        self._nav_plan: tuple[float, list[Point]] | None = None
        self._person_logs: list[str] = []
        self._fallbacks = 0  # 사람 판단을 끝내고 라이다 흐름으로 넘긴 횟수

    # ---- 노드가 넣는 입력: 비전 감지(map 틀), nav_goal 다리의 Nav2 길 ----
    def see(self, now: float, items: Sequence[Seen], lost: bool = False) -> None:
        self._vision = (now, tuple(items), lost)

    def nav_plan(self, now: float, points: Sequence[Point]) -> None:
        pts = [(float(x), float(y)) for x, y in points]
        self._nav_plan = (now, pts) if len(pts) >= 2 else None

    # ---- 보고: 서 있는 동안 물체 자리와 종류 ----
    def person_obstacle(self) -> tuple[float, float, str] | None:
        h = self._hold
        if h is None or h.phase == DETOUR:
            return None
        return (h.point[0], h.point[1], h.kind)

    def take_person_logs(self) -> list[str]:
        out, self._person_logs = self._person_logs, []
        return out

    def _person_holding(self) -> bool:
        return self._hold is not None

    def _person_standing(self) -> bool:
        return self._hold is not None and self._hold.phase != DETOUR

    def _log(self, text: str) -> None:
        self._person_logs.append(text)

    # ---- 비전 판단 ----
    def _vision_fresh(self, now: float) -> bool:
        v = self._vision
        return v is not None and not v[2] and now - v[0] <= self.pp.stale_s

    def _in_way(self, now: float, line: Polyline, here_s: float,
                corridor: float) -> list[tuple[float, Seen]]:
        if not self._vision_fresh(now):
            return []
        out = []
        for d in self._vision[1]:
            along = along_on(line, here_s, (d.x, d.y), corridor, self.pp.stop_m)
            if along is not None:
                out.append((along, d))
        out.sort(key=lambda t: t[0])
        return out

    # 길 위 stop_m 안 물체: 비전이 살아 있으면 비전 감지, 끊겼으면 라이다 장애물을 사람으로 본다
    def _ways(self, now: float, line: Polyline, here_s: float, corridor: float,
              obstacle: Obstacle) -> list[tuple[float, Seen]]:
        if self._vision_fresh(now):
            return self._in_way(now, line, here_s, corridor)
        hit = self._lidar_way(line, here_s, obstacle)
        return [hit] if hit is not None else []

    # 막힌 표본이 stop_m 안에서 시작하면 그 막힌 줄의 가운데를 물체 자리로 본다
    # 찾는 끝(stop_m + rejoin_m)까지 막혔으면 긴 물체: 그 끝을 자리로 둬 합류점이 너머에 놓이게 한다
    def _lidar_way(self, line: Polyline, here_s: float,
                   obstacle: Obstacle) -> tuple[float, Seen] | None:
        reach = min(here_s + self.pp.stop_m, line.length)
        if reach <= here_s:
            return None
        step = self.p.block_sample_m
        near = line.sample(here_s, reach, step)
        if not obstacle(near):
            return None
        lo, hi = 0, len(near) - 1  # 처음 막힌 표본을 반씩 나눠 찾는다
        while lo < hi:
            mid = (lo + hi) // 2
            if obstacle(near[:mid + 1]):
                hi = mid
            else:
                lo = mid + 1
        first = here_s + (reach - here_s) * lo / max(1, len(near) - 1)
        far = min(reach + self.pp.rejoin_m, line.length)
        coarse = max(step, END_STEP_M)
        last, s = first, first + coarse
        while s <= far + 1e-9 and obstacle([line.point_at(s)]):
            last, s = s, s + coarse
        at = far if s > far + 1e-9 else (first + last) / 2.0
        x, y = line.point_at(at)
        return (first - here_s, Seen(PERSON, x, y))

    # 지금 달리는 길과 판단 폭: 고정 경로는 경로, nav_goal은 새 Nav2 길
    # Nav2 길은 전역 코스트맵이 실은 물체를 팽창만큼 비켜 그려지므로 폭을 plan_bend_m만큼 넓힌다
    # Nav2 길이 없거나 안 맞으면 목표까지 곧은 줄과 바라보는 쪽 줄을 본다(path_only면 안 봄)
    def _live_lines(self, g, pose, now: float,
                    path_only: bool = False) -> list[tuple[Polyline, float, float]]:
        corridor = self.pp.corridor_m
        if isinstance(g, Move):
            return [(g.route, g.s, corridor)]
        here = (float(pose[0]), float(pose[1]))
        plan = self._nav_plan
        if plan is not None and now - plan[0] <= self.pp.plan_fresh_s:
            line = Polyline(plan[1])
            if math.dist(line.points[-1], g.target[:2]) <= self.p.arrival_tolerance_m:
                s, off = line.project(here)
                if off <= self.p.connect_tolerance_m:
                    return [(line, s, corridor + self.pp.plan_bend_m)]
        if path_only:
            return []
        reach = self.pp.stop_m + self.pp.rejoin_m
        ahead = (here[0] + reach * math.cos(pose[2]), here[1] + reach * math.sin(pose[2]))
        return [(Polyline([here, (float(g.target[0]), float(g.target[1]))]), 0.0, corridor),
                (Polyline([here, ahead]), 0.0, corridor)]

    def _person_can_start(self, g) -> bool:
        if self._recovery is not None or self._handing_over(g):
            return False
        if isinstance(g, Move):
            return g.nav_running and g.waiting_since is None
        return isinstance(g, NavGoal) and g.seq > 0

    # ---- tick: 서기 시작, 기다림, 우회 감시 ----
    def _watch_person(self, now: float, g, pose, speed, obstacle: Obstacle) -> list:
        if not self.pp.enabled or pose is None:
            return []
        h = self._hold
        if h is None:
            if not isinstance(g, (Move, NavGoal)) or not self._person_can_start(g):
                return []
            # 라이다는 실제로 달리는 길(고정 경로, Nav2 길)에서만 본다: 곧은 줄은 진열대를 지난다
            lines = self._live_lines(g, pose, now, path_only=not self._vision_fresh(now))
            for line, here_s, corridor in lines:
                ways = self._ways(now, line, here_s, corridor, obstacle)
                if ways:
                    cmds = self._person_stop(g, now, line, here_s, ways, corridor)
                    if self.pp.resume_straight and isinstance(g, NavGoal):
                        here = (float(pose[0]), float(pose[1]))
                        goal = (float(g.target[0]), float(g.target[1]))
                        if math.dist(here, goal) > 1e-3:
                            self._hold.straight = Polyline([here, goal])
                    return cmds
            return []
        if not isinstance(g, (Move, NavGoal)):
            self._hold = None
            return []
        if h.phase == DETOUR:
            return self._watch_detour(h, now, pose, speed, obstacle)
        if not h.settled:
            cmds = self._watch_settle(h, now, pose, speed, obstacle)
            if not h.settled or self._hold is not h:
                return cmds
        if h.phase == PLAN:
            return self._watch_plan(h, now, pose, obstacle)
        return self._watch_wait(g, h, now, pose, obstacle)

    # 멈춘 동작이 답하고 로봇이 설 때까지는 아무것도 새로 보내지 않는다
    def _watch_settle(self, h: Hold, now: float, pose, speed, obstacle: Obstacle) -> list:
        self._note_seen(h, now, pose, obstacle)
        if self._motion_ended(now, speed):
            h.settled = True
            return []
        if now - h.stop_at >= self.p.retreat_stop_wait_s:
            self._log("PERSON_STOP_TIMEOUT")
            return self._end_active(TIMEOUT, stop=True)
        return []

    def _watch_plan(self, h: Hold, now: float, pose, obstacle: Obstacle) -> list:
        self._note_seen(h, now, pose, obstacle)
        if now - h.asked_at >= self.pp.plan_timeout_s:
            return self._detour_failed(h, now, "plan_timeout")
        return []

    # 다시 갈 길: 원래 길 밖(우회 중 섬)이면 지금 자리에서 원래 길로 돌아가는 줄부터
    def _wait_line(self, h: Hold, pose) -> Polyline:
        return self._rest_line(h.ref, pose)

    def _rest_line(self, ref: Polyline, pose) -> Polyline:
        rest = ref.rest(ref.project(pose[:2], s_max=self.pp.detour_max_m)[0])
        here = (float(pose[0]), float(pose[1]))
        if math.dist(here, rest[0]) > self.p.connect_tolerance_m / 10.0:
            rest = [here, *rest]
        return Polyline(rest)

    # "다시 가도 되나"를 볼 줄: resume_straight면 선 때 자리 → 선 때 목표 곧은 줄(사용자 12-11 22:00 결정)
    def _resume_line(self, h: Hold, pose, line: Polyline) -> tuple[Polyline, str]:
        if h.straight is None:
            return line, "path"
        return self._rest_line(h.straight, pose), "straight"

    # 다시 갈 길 위 물체를 다시 보면 자리와 본 시각을 고친다(비전이 끊기면 라이다로, 사람으로 본다)
    # 서 있는 동안 "다시 가도 되나"는 선 때 폭과 상관없이 corridor_m으로 본다(사용자 12-11 결정)
    def _note_seen(self, h: Hold, now: float, pose,
                   obstacle: Obstacle) -> list[tuple[float, Seen]]:
        line = self._wait_line(h, pose)
        check, which = self._resume_line(h, pose, line)
        fresh = self._vision_fresh(now)
        last = h.point
        ways = self._ways(now, check, 0.0, self.pp.corridor_m, obstacle)
        if not fresh:
            blocked_on = [which] if ways else []
            if check is not line:  # 라이다는 곧은 줄과 오늘 보던 Nav2 길을 모두 본다(어느 하나라도 막히면 막힘)
                hit = self._lidar_way(line, 0.0, obstacle)
                if hit is not None:
                    blocked_on.append("path")
                    ways = ways or [hit]
            held = (not ways and not self.pp.cut_lidar_resume
                    and h.kind == PERSON and h.saw_person)
            self._log_lidar(h, now, check, which, obstacle, ways, held, blocked_on)
            if held:  # 사람을 본 뒤 비전이 끊겼다: 라이다로 다시 가지 않고 마지막 자리에 있다고 본다
                ways = [(0.0, Seen(PERSON, last[0], last[1]))]
        if ways:
            first = ways[0][1]
            h.point, h.seen_at = (first.x, first.y), now
            seen = _first_person(ways) if fresh else None
            if seen is not None:
                h.vision_at = seen
            if fresh and first.kind == PERSON:
                h.saw_person = True
                self._note_leaving(h, now, line.project(h.point)[1])
            else:
                h.off_mark = None  # 라이다 자리 · 카트는 멀어짐을 재지 않는다
        else:
            h.off_mark = None  # 못 본 사이를 건너 재지 않는다
        if h.kind == CART:  # 카트로 선 동안 선 때 폭 안의 사람은 사람 기다림으로 올린다(좁히지 않음)
            wide = ways if h.corridor <= self.pp.corridor_m and check is line else self._ways(
                now, line, 0.0, h.corridor, obstacle)
            if any(d.kind == PERSON for _, d in wide):
                h.kind = PERSON
                h.saw_person = h.saw_person or fresh
                if fresh:
                    h.vision_at = _first_person(wide)
                h.next_try = max(h.next_try, h.since + self.pp.wait_s)
        return ways

    # 비전이 끊겨 라이다가 정한 때 근거를 남긴다. obstacle은 줄 위 표본 점마다 로컬 코스트맵 칸 하나의
    # 비용이 inscribed(99) 이상인지 본다(노드 _obstacle): 폭 없이 점 아래 칸만, 답은 참 · 거짓뿐이다
    # person은 비전이 마지막으로 본 자리(없으면 서기 자리), estimate는 이번 라이다 검사가 찾은 자리
    def _log_lidar(self, h: Hold, now: float, line: Polyline, which: str, obstacle: Obstacle,
                   ways: list, held: bool, blocked_on: list[str]) -> None:
        result = "blocked" if ways else "clear"
        said = h.lidar_said
        if said is not None and said[1] == result and now - said[0] < LIDAR_LOG_S:
            return
        h.lidar_said = (now, result)
        last = h.vision_at if h.vision_at is not None else h.point
        reach = min(self.pp.stop_m, line.length)
        pts = line.sample(0.0, reach, self.p.block_sample_m)
        near = [q for q in pts if math.dist(q, last) <= LIDAR_NEAR_M]
        hit = sum(1 for q in near if obstacle([q]))
        closest = min(math.dist(q, last) for q in pts)
        est = f"({ways[0][1].x:.2f},{ways[0][1].y:.2f})" if ways else "none"
        self._log(f"PERSON_LIDAR result={result} line={which} "
                  f"blocked_on={','.join(blocked_on) or 'none'} reach={reach:.2f} width=cell "
                  f"points={len(pts)} near={len(near)} near_blocked={hit} "
                  f"near_r={LIDAR_NEAR_M:.2f} min_to_person={closest:.2f} "
                  f"person=({last[0]:.2f},{last[1]:.2f}) estimate={est}"
                  + (" held=person" if held else ""))

    # clear_s마다 다시 갈 길에서 옆 거리가 leave_mps 빠르기 넘게 늘었으면 멀어지는 중으로 둔다(이 서기 동안 유지)
    def _note_leaving(self, h: Hold, now: float, off: float) -> None:
        if h.off_mark is None:
            h.off_mark = (now, off)
            return
        t0, off0 = h.off_mark
        if now - t0 >= self.pp.clear_s:
            if off - off0 >= self.pp.leave_mps * (now - t0):
                h.leaving = True
            h.off_mark = (now, off)

    # 지금 길 위 첫 물체가 멀어지는 사람이면 우회 물음을 미룬다: 그사이 비키면 우회 없이 간다
    # 상한은 선 때부터 wait_s + leave_defer_s(우회 실패 뒤 재시도에도 새로 늘리지 않는다)
    def _leave_deferred(self, h: Hold, now: float, first: Seen) -> bool:
        if not h.leaving or first.kind != PERSON or not self._vision_fresh(now):
            return False
        if now >= h.since + self.pp.wait_s + self.pp.leave_defer_s:
            return False
        if not h.deferred:
            h.deferred = True
            self._log(f"PERSON_DEFER kind={h.kind} why=leaving max={self.pp.leave_defer_s:.1f}s")
        return True

    def _person_stop(self, g, now: float, line: Polyline, here_s: float,
                     ways: list[tuple[float, Seen]], corridor: float) -> list:
        along, first = ways[0]
        kind = PERSON if any(d.kind == PERSON for _, d in ways) else CART
        wait = self.pp.wait_s if kind == PERSON else self.pp.cart_settle_s
        self._hold = Hold(kind, now, (first.x, first.y), Polyline(line.rest(here_s)),
                          seen_at=now, next_try=now + wait, stop_at=now, corridor=corridor,
                          saw_person=kind == PERSON and self._vision_fresh(now),
                          vision_at=_first_person(ways) if self._vision_fresh(now) else None)
        self._stopped_since = None
        if isinstance(g, Move) and g.blocked_since is None:
            g.blocked_since = now  # 라이다 막힘과 같은 시간 한도(block_timeout_s)
        # 폭은 비전 판단에만 쓴다: 라이다는 길 위 표본만 보므로 by=lidar만 남긴다
        how = f" width={corridor:.2f}" if self._vision_fresh(now) else " by=lidar"
        self._log(f"PERSON_STOP kind={kind} along={along:.2f} "
                  f"at=({first.x:.2f},{first.y:.2f}){how}")
        return self._pause_leg(g)

    # 주행만 멈추고 goal은 열어 둔다. 늦게 오는 취소 결과는 seq가 달라 흘려보낸다
    def _pause_leg(self, g) -> list:
        if isinstance(g, NavGoal):
            return self._goals.pause(g)
        cmds = []
        if self._nav_running:
            self._nav_running = False
            cmds.append(CancelNav())
        g.nav_running = False
        self._seq += 1
        g.seq = self._seq
        return cmds

    def _ref_s(self, h: Hold, pose) -> float:
        return h.ref.project(pose[:2], s_max=self.pp.detour_max_m)[0]

    def _watch_wait(self, g, h: Hold, now: float, pose, obstacle: Obstacle) -> list:
        ways = self._note_seen(h, now, pose, obstacle)
        if ways:
            if (now >= h.next_try and h.tries < self.pp.detour_tries
                    and not self._leave_deferred(h, now, ways[0][1])):
                return self._ask_detour(g, h, now, pose)
            return []
        if now - h.seen_at < self.pp.clear_s:
            return []
        # 비전은 살아 있는데 비전에 없고 라이다가 길 위에 무언가를 보면 판단 없음: 라이다 흐름으로
        # resume_straight면 곧은 줄과 오늘 보던 Nav2 길을 모두 본다(어느 하나라도 막히면 넘김)
        wait = self._wait_line(h, pose)
        line, which = self._resume_line(h, pose, wait)
        if self._vision_fresh(now) and any(
                obstacle(c.sample(0.0, self.pp.stop_m, self.p.block_sample_m))
                for c in ((line,) if line is wait else (line, wait))):
            return self._person_fallback(g, now, pose, "lidar_only")
        how = f"width={self.pp.corridor_m:.2f}" if self._vision_fresh(now) else "by=lidar"
        if self.pp.resume_straight:
            how += f" line={which}"
        self._log(f"PERSON_RESUME kind={h.kind} after={now - h.since:.1f}s {how}")
        return self._person_resume(g, now, pose)

    # ---- 우회: 길을 묻고, 검사하고, 고정 경로처럼 따른다 ----
    def _no_detour(self, g) -> str:
        if not self.pp.zones:
            return "no_zones"
        if any(g.target_id.startswith(p) for p in self.pp.no_detour_prefixes if p):
            return "no_detour_leg"
        return ""

    def _ask_detour(self, g, h: Hold, now: float, pose) -> list:
        why = self._no_detour(g)
        if why:
            h.tries = self.pp.detour_tries
            self._log(f"PERSON_HOLD kind={h.kind} why={why}")
            return []
        h.tries += 1
        far_s = max(self._ref_s(h, pose), h.ref.project(h.point)[0])
        join_s = min(far_s + self.pp.rejoin_m, h.ref.length)
        h.goal, h.goal_yaw = h.ref.point_at(join_s), h.ref.heading_at(join_s)
        h.rects = tuple(zones_on(self.pp.zones,
                                 h.ref.sample(0.0, join_s, self.p.block_sample_m)))
        self._seq += 1
        h.seq, h.phase, h.asked_at = self._seq, PLAN, now
        self._log(f"PERSON_PLAN kind={h.kind} try={h.tries} "
                  f"to=({h.goal[0]:.2f},{h.goal[1]:.2f})")
        return [PlanPath(h.seq, (float(pose[0]), float(pose[1]), float(pose[2])),
                         (h.goal[0], h.goal[1], h.goal_yaw))]

    def plan_result(self, seq: int, points: Sequence[Point], now: float,
                    pose: Sequence[float] | None, obstacle: Obstacle) -> list:
        h = self._hold
        if h is None or h.phase != PLAN or seq != h.seq or pose is None:
            return []
        self._note_seen(h, now, pose, obstacle)
        if now - h.seen_at >= self.pp.clear_s:
            h.phase = WAIT  # 그사이 비켰다: 기다림 감시가 이어 간다
            return []
        if now < h.next_try:  # 카트가 사람이 됐다: 사람 기다림 뒤 다시 묻는다(이번 물음은 세지 않음)
            h.phase, h.tries = WAIT, h.tries - 1
            return []
        pts = [(float(x), float(y)) for x, y in points]
        start = (float(pose[0]), float(pose[1]))
        seen = [h.point]
        if self._vision_fresh(now):
            seen += [(d.x, d.y) for d in self._vision[1]]
        why = detour_problem(pts, start, h.goal, h.rects, seen, self.pp,
                             self.p.connect_tolerance_m)
        if not why:
            line = Polyline(pts)
            if obstacle(line.sample(0.0, line.length, self.p.block_sample_m)):
                why = COSTMAP
        if why:
            return self._detour_failed(h, now, why)
        h.phase, h.detour = DETOUR, Polyline(pts)
        self._nav_running = True
        self._nav_live[h.seq] = math.inf
        self._stopped_since = None
        self._log(f"PERSON_DETOUR kind={h.kind} length={h.detour.length:.2f} "
                  f"controller={self.pp.detour_controller}")
        return [SendPath(h.seq, poses_along(pts, h.goal_yaw, self.p.path_step_m),
                         final_goal=False, controller=self.pp.detour_controller)]

    # 우회 중: 우회 길 위 stop_m 안에 물체를 보거나(비전, 끊겼으면 라이다),
    # 선 채로 라이다가 앞을 막히게 보면 그만두고 선다
    def _watch_detour(self, h: Hold, now: float, pose, speed, obstacle: Obstacle) -> list:
        s, _ = h.detour.project(pose[:2])
        ways = self._ways(now, Polyline(h.detour.rest(s)), 0.0, self.pp.corridor_m, obstacle)
        if ways:
            first = ways[0][1]
            h.point, h.seen_at = (first.x, first.y), now
            fresh = self._vision_fresh(now)
            seen = _first_person(ways) if fresh else None
            if seen is not None:
                h.vision_at = seen
            if first.kind == PERSON:
                h.kind = PERSON
                h.saw_person = h.saw_person or fresh
            return self._stop_detour(h, now, "seen")
        lin, ang = speed
        if abs(lin) < self.p.stopped_speed_mps and abs(ang) < self.p.stopped_turn_rps:
            if self._stopped_since is None:
                self._stopped_since = now
        else:
            self._stopped_since = None
        if self._stopped_since is None or now - self._stopped_since < self.p.block_report_s:
            return []
        if not obstacle(h.detour.sample(s, s + self.p.block_lookahead_m,
                                        self.p.block_sample_m)):
            return []
        return self._stop_detour(h, now, "blocked")

    def _stop_detour(self, h: Hold, now: float, why: str) -> list:
        cmds = []
        if self._nav_running:
            self._nav_running = False
            cmds.append(CancelNav())
        h.settled, h.stop_at = False, now
        return cmds + self._detour_failed(h, now, why)

    def _person_nav_result(self, seq: int, outcome: str, now: float, pose) -> list | None:
        h = self._hold
        if h is None or h.phase != DETOUR or seq != h.seq:
            return None
        self._nav_running = False
        if outcome == "succeeded":
            self._log(f"PERSON_REJOIN kind={h.kind} after={now - h.since:.1f}s")
            return self._person_resume(self._active, now, pose)
        h.settled, h.stop_at = False, now  # 로봇이 설 때까지 다시 묻지 않는다
        return self._detour_failed(h, now, f"follow_{outcome}")

    def _detour_failed(self, h: Hold, now: float, why: str) -> list:
        h.phase, h.detour = WAIT, None
        h.off_mark = None  # 우회하는 동안은 재지 않았다: 그 앞뒤를 이어 재지 않는다
        h.next_try = max(h.next_try, now + self.pp.retry_s)  # 사람으로 올린 기다림은 지킨다
        h.seen_at = max(h.seen_at, now)  # 비킨 것으로 보기 전에 다시 본다
        left = self.pp.detour_tries - h.tries
        self._log(f"PERSON_DETOUR_REJECT why={why} tries_left={max(left, 0)}")
        return []

    # ---- 끝내기: 원래 길로, 또는 라이다 흐름으로 ----
    def _person_resume(self, g, now: float, pose) -> list:
        self._hold = None
        self._stopped_since = None
        if isinstance(g, Move):
            g.blocked_since = None
            return self._send_rest(g, now, pose)
        if isinstance(g, NavGoal):
            return self._goals.send(g, now, pose)
        return []

    def _person_fallback(self, g, now: float, pose, why: str) -> list:
        self._hold = None
        self._fallbacks += 1
        self._log(f"PERSON_FALLBACK why={why} count={self._fallbacks}")
        if isinstance(g, Move):
            g.waiting_since = now  # 라이다 흐름: 길이 트이면 남은 길을 다시 보낸다
            return []
        return self._goals.send(g, now, pose)  # Nav2에 맡긴다(꺼 둔 때와 같음)
