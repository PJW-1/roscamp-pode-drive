# ---- 회전 안전(rotate_guard) 믹스인: 제자리로 돌 자리를 미리 보고, 막혔으면 곧게 옮긴 뒤 돈다 ----
# 설계: docs/rotate_safe_design_2026-12-10.md
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from pode_fsm.commands import CancelNav, SendPath
from pode_fsm.geometry import Point, Polyline, joined_rest, poses_along, poses_backing
from pode_fsm.loc_trust import Log
from pode_fsm.nav_goal import NavGoal, NavGoals
from pode_fsm.records import Move
from pode_fsm.results import IDLE, Finish
from pode_fsm.sweep import Site, Spot, _carrot, find_spot, turn_sites

STOP, GO, TURN, HOLD = "stop", "go", "turn", "hold"
_PASS_M = 0.02  # 회전 자리를 이만큼 지나면 본 것으로 친다


# ---- 진행 중 옮기기 기록 ----
@dataclass
class TurnFix:
    kind: str  # "start" | "corner" | "end" | "nav_start"
    site: str  # R1 ~ R7
    phase: str
    phase_since: float
    hit: Point | None = None
    seq: int = -1  # go · turn 단계의 FollowPath seq(보내기 전 -1: 어떤 결과와도 맞지 않음)
    allowance: float = 0.0
    turn_to: float | None = None  # 앞 자리(corner · end)에서 돌 방향
    s_after: float | None = None  # 고정 경로 꺾임: 이어 갈 때 진행 위치 하한(경로 s)
    held: bool = False


def _yaw_text(v: float | None) -> str:
    return "disc" if v is None else f"{v:.2f}"


def _xy(p: Sequence[float] | None) -> str:
    return "none" if p is None else f"({float(p[0]):.3f},{float(p[1]):.3f})"


class RotateGuard:
    # ---- 켜짐과 빼는 목록 ----
    def _skip_ids(self) -> set[str]:
        return set(self.p.guard_skip_ids.split())

    def _guard_on(self, g) -> bool:
        return (self.p.rotate_guard and isinstance(g, (Move, NavGoal))
                and g.target_id not in self._skip_ids())

    def _is_nav(self, g) -> bool:
        return isinstance(g, NavGoal)

    # ---- costmap 질의: None 빔, 점 걸림, False 모름(costmap 없음) ----
    def _sweep(self, op: str, x: float, y: float, a: float = 0.0, b: float = 0.0,
               side: float = 0.0):
        q = getattr(self._seen, "sweep", None)
        if q is None:
            return False
        if op == "body":  # 곧은 길 표본 사이(0.01 m)를 덮으려고 여유에 0.005를 더한다
            return q("body", x, y, a, 0.0, self.p.rotate_guard_margin_m + 0.005, 0.0, True, side)
        return q(op, x, y, a, b, self.p.rotate_guard_margin_m, self.p.rotate_guard_extra_rad)

    @staticmethod
    def _hit(v) -> bool:
        return v is not None and v is not False

    def _glog(self, g, text: str) -> Log:
        return Log("info", f"ROTATE_GUARD {text} leg={g.target_id}")

    # ---- 보낼 경로의 회전 자리(두 앞보기로 본 것을 합침) ----
    def _sites_of(self, points: Sequence[Point], robot_yaw: float | None,
                  final_yaw: float | None, nav: bool) -> list[Site]:
        min_rad = self.p.rotate_guard_nav_min_rad if nav else self.p.rotate_guard_min_rad
        out: list[Site] = []
        for look in (self.p.rotate_guard_lookahead_min_m, self.p.rotate_guard_lookahead_max_m):
            out += turn_sites(points, robot_yaw, final_yaw, look, min_rad,
                              self.p.rotate_guard_goal_yaw_rad)
        return sorted(out, key=lambda st: st.s)

    @staticmethod
    def _final_yaw(g) -> float | None:
        if isinstance(g, Move) and (not g.final_goal or g.free_heading):
            return None
        return float(g.target[2])

    def _blocked_site(self, sites: Sequence[Site], s_now: float, look: float):
        for st in sites:
            if st.s < s_now - _PASS_M or st.s - s_now > look:
                continue
            hit = self._sweep("turn", st.x, st.y, st.yaw_from, st.yaw_to)
            if self._hit(hit):
                return st, hit
        return None

    # ---- 고정 경로 보내기 전 검사(_send_rest에서 부른다): 막혔으면 보내지 않고 옮기기 시작 ----
    def _guard_move_send(self, g: Move, now: float, pose: Sequence[float],
                         rest: Sequence[Point]) -> list | None:
        sites = self._sites_of(rest, float(pose[2]), self._final_yaw(g), nav=False)
        g.sites = [st for st in sites if st.kind != "start"]
        found = self._blocked_site(sites, 0.0, self.p.rotate_guard_look_m)
        if found is None:
            return None
        st, hit = found
        return self._begin_fix(g, now, st, hit, nav=False)

    # ---- Nav2 goal 보내기(모든 NavGoal 보내기가 여기를 지난다): 출발 자리 한 바퀴 검사(R4) ----
    def _send_goal(self, g: NavGoal, now: float, pose: Sequence[float] | None,
                   skip_disc: bool = False) -> list:
        g.plan, g.plan_seq, g.sites = None, 0, []
        g.ahead_stopped, g.clear_since = False, None
        if self._guard_on(g) and not skip_disc and pose is not None and g.fix is None:
            hit = self._sweep("disc", float(pose[0]), float(pose[1]))
            if self._hit(hit):
                st = Site("nav_start", 0.0, float(pose[0]), float(pose[1]), float(pose[2]),
                          float(pose[2]), float(pose[2]))
                return self._begin_fix(g, now, st, hit, nav=True)
        return self._goals.send(g, now, pose)

    # ---- Nav2 계획 받기(노드의 plan 구독) ----
    def nav_plan(self, points: Sequence[Sequence[float]]) -> None:
        g = self._active
        if not isinstance(g, NavGoal) or g.seq == 0 or g.fix is not None or g.ahead_stopped:
            return
        if not (self._guard_on(g) or self._nav_ahead_on(g)) or not points:
            return
        pts = [(float(p[0]), float(p[1])) for p in points]
        g.plan, g.plan_seq = Polyline(pts), g.seq
        g.sites = (self._sites_of(pts, None, float(g.target[2]), nav=True)
                   if self._guard_on(g) else [])

    # ---- 옮기기 시작: 달리던 것을 취소하고 멈추기를 기다린다 ----
    def _begin_fix(self, g, now: float, st: Site, hit, nav: bool) -> list:
        label = {"start": "R1", "corner": "R2", "end": "R3", "nav_start": "R4"}[st.kind]
        if nav and st.kind in ("start", "corner", "end"):
            label = {"start": "R7", "corner": "R5", "end": "R6"}[st.kind]
        fx = TurnFix(st.kind, label, STOP, now, hit=hit)
        g.fix = fx
        cmds: list = [self._glog(g, f"kind=blocked site={label} at={_xy((st.x, st.y))} "
                                    f"from={st.yaw_from:.2f} to={_yaw_text(st.yaw_to if st.kind != 'nav_start' else None)} "
                                    f"hit={_xy(hit)}")]
        return cmds + self._stop_motion(g)

    def _r7_fix(self, g, now: float, pose, b: float, hit) -> list:
        st = Site("start", 0.0, float(pose[0]), float(pose[1]), float(pose[2]), b, float(pose[2]))
        cmds = self._begin_fix(g, now, st, hit, nav=self._is_nav(g))
        g.fix.site = "R7"
        cmds[0] = self._glog(g, f"kind=blocked site=R7 at={_xy(pose)} from={float(pose[2]):.2f} "
                                f"to={b:.2f} hit={_xy(hit)}")
        return cmds

    def _stop_motion(self, g) -> list:
        cmds: list = []
        if isinstance(g, Move):
            g.nav_running = False
        if self._nav_running:
            self._nav_running = False
            cmds.append(CancelNav())
        return cmds + self._goals.stop()

    # ---- 매 주기: 앞 회전 자리 감시(R2 · R3 · R5 · R6), 흉내가 못 본 회전(R7), 옮기기 진행 ----
    def _watch_guard(self, now: float, g, pose, speed) -> list:
        fx = g.fix
        if fx is None:
            return self._guard_scan(now, g, pose, speed) if self._guard_on(g) else []
        if fx.phase == STOP:
            if pose is not None and (self._motion_ended(now, speed)
                                     or now - fx.phase_since > self.p.retreat_stop_wait_s):
                return self._plan_fix(g, now, pose)
            return []
        if fx.phase in (GO, TURN):
            if now - fx.phase_since > fx.allowance:
                return self._hold_fix(g, now, pose, f"{fx.phase}_timeout")
            return []
        if fx.phase == HOLD and pose is not None and now - fx.phase_since >= self.p.block_clear_s:
            fx.phase_since = now
            return self._plan_fix(g, now, pose)
        return []

    def _guard_line(self, g, pose):
        """지금 달리는 길(고정 경로는 보낸 경로, Nav2 goal은 받은 계획)과 그 위 로봇 자리."""
        if isinstance(g, Move):
            if not g.nav_running or g.sent is None:
                return None
            return self._ahead_from(g, pose)
        if g.seq == 0 or g.plan is None or g.plan_seq != g.seq or g.ahead_stopped:
            return None
        return g.plan, g.plan.project(pose[:2])[0]

    def _guard_scan(self, now: float, g, pose, speed) -> list:
        if pose is None:
            return []
        got = self._guard_line(g, pose)
        if got is None:
            return []
        line, s_now = got
        found = self._blocked_site(g.sites, s_now, self.p.rotate_guard_look_m)
        if found is not None:
            st, hit = found
            return self._begin_fix(g, now, st, hit, nav=self._is_nav(g))
        lin, ang = speed
        if abs(lin) >= self.p.stopped_speed_mps or abs(ang) < self.p.stopped_turn_rps:
            return []
        c = _carrot(line, s_now, self.p.rotate_guard_lookahead_min_m, 0.005)
        x, y, yaw = (float(v) for v in pose[:3])
        if math.dist((x, y), c) < 1e-6:
            return []
        b = math.atan2(c[1] - y, c[0] - x)
        if abs(math.remainder(b - yaw, math.tau)) <= 0.1:
            return []
        hit = self._sweep("turn", x, y, yaw, b)
        return self._r7_fix(g, now, pose, b, hit) if self._hit(hit) else []

    # ---- 멈춘 실제 자세에서 옮길 자리 정하기 ----
    def _plan_fix(self, g, now: float, pose) -> list:
        fx = g.fix
        if fx.kind in ("start", "nav_start"):
            return self._plan_here(g, now, pose)
        return self._plan_ahead(g, now, pose)

    def _start_turns(self, g, pose) -> list[float] | None:
        """지금 자세에서 출발할 때 돌 방향들. None이면 모름(한 바퀴로 본다)."""
        x, y, yaw = (float(v) for v in pose[:3])
        if isinstance(g, Move):
            rest, _, _ = joined_rest(g.route, max(self._track(g, pose), g.s_floor),
                                     self.p.turn_radius_m, pose, self.p.join_min_off_m,
                                     self.p.join_slope)
            sites = self._sites_of(rest, yaw, self._final_yaw(g), nav=False)
            return [st.yaw_to for st in sites if st.kind == "start"
                    or (st.kind == "end" and st.s <= 1e-6)]
        if g.fix.kind == "nav_start" or g.plan is None:
            return None
        line = g.plan
        s_now = line.project((x, y))[0]
        out = []
        for look in (self.p.rotate_guard_lookahead_min_m, self.p.rotate_guard_lookahead_max_m):
            c = _carrot(line, s_now, look, 0.005)
            if math.dist((x, y), c) > 1e-6:
                b = math.atan2(c[1] - y, c[0] - x)
                if abs(math.remainder(b - yaw, math.tau)) > 0.1:
                    out.append(b)
        return out

    def _plan_here(self, g, now: float, pose) -> list:
        fx = g.fix
        x, y, yaw = (float(v) for v in pose[:3])
        turns = self._start_turns(g, pose)

        def free_turn(qx: float, qy: float) -> bool:
            if turns is None:
                return not self._hit(self._sweep("disc", qx, qy))
            return all(not self._hit(self._sweep("turn", qx, qy, yaw, b)) for b in turns)

        if turns == [] or free_turn(x, y):
            return self._resume_fix(g, now, pose)
        if g.fixes >= self.p.rotate_guard_max_fixes:
            return self._hold_fix(g, now, pose, "max_fixes")

        def free_body(qx: float, qy: float, side: float) -> bool:
            return not self._hit(self._sweep("body", qx, qy, yaw, side=side))

        spot = find_spot(free_turn, free_body, x, y, yaw, self.p.rotate_guard_step_m,
                         self.p.rotate_guard_shift_max_m)
        if spot is None:
            return self._hold_fix(g, now, pose, "no_spot")
        return self._go_straight(g, now, pose, spot, free_body)

    def _go_straight(self, g, now: float, pose, spot: Spot, free_body) -> list:
        x, y, yaw = (float(v) for v in pose[:3])
        back = spot.d < 0.0
        # 목표 확인 xy 허용(뒤 0.02, 앞 0.05)만큼 덜 가고 성공할 수 있어, 길이 비면 그만큼 더 간다
        over = 0.02 if back else 0.05
        sign = -1.0 if back else 1.0
        d = abs(spot.d)
        cu, su = math.cos(yaw), math.sin(yaw)
        extra = 0.0
        while extra + 0.01 <= over + 1e-9 and free_body(x + sign * (d + extra + 0.01) * cu,
                                                         y + sign * (d + extra + 0.01) * su, sign):
            extra += 0.01
        end = (x + sign * (d + extra) * cu, y + sign * (d + extra) * su)
        pts = [(x, y), end]
        poses = poses_backing(pts, self.p.path_step_m) if back else poses_along(pts, yaw,
                                                                                 self.p.path_step_m)
        log = self._glog(g, f"kind=shift site={g.fix.site} d={spot.d:+.3f} spot={_xy((spot.x, spot.y))}")
        return [log] + self._send_fix_path(g, now, poses, reverse=back, free_heading=not back,
                                           phase=GO, allowance=(d + extra) / 0.03 + 8.0)

    def _fix_line(self, g, pose) -> Polyline | None:
        """멈춘 자세에서 앞으로 남은 길(로봇 자리에서 시작)."""
        if isinstance(g, Move):
            rest, _, _ = joined_rest(g.route, max(self._track(g, pose), g.s_floor),
                                     self.p.turn_radius_m, pose, self.p.join_min_off_m,
                                     self.p.join_slope)
            return Polyline([(float(pose[0]), float(pose[1])), *rest])
        if g.plan is None:
            return None
        s_now = g.plan.project(pose[:2])[0]
        return Polyline([(float(pose[0]), float(pose[1])), *g.plan.rest(s_now)])

    def _plan_ahead(self, g, now: float, pose) -> list:
        fx = g.fix
        line = self._fix_line(g, pose)
        if line is None:
            return self._resume_fix(g, now, pose)
        sites = [st for st in self._sites_of(line.points, None, self._final_yaw(g),
                                             nav=self._is_nav(g))
                 if st.kind != "start" and st.s <= self.p.rotate_guard_look_m + 0.1]
        blocked = None
        for st in sites:
            hit = self._sweep("turn", st.x, st.y, st.yaw_from, st.yaw_to)
            if self._hit(hit):
                blocked = (st, hit)
                break
        if blocked is None:
            return self._resume_fix(g, now, pose)
        st, fx.hit = blocked
        if g.fixes >= self.p.rotate_guard_max_fixes:
            return self._hold_fix(g, now, pose, "max_fixes")
        limit = self.p.rotate_guard_shift_max_m
        if st.kind == "end":  # 돈 뒤에도 도착 허용 안에 들어야 한다(0.05는 앞 경로 목표 확인 xy 허용)
            limit = min(limit, max(0.0, self.p.arrival_tolerance_m - 0.05))

        def free_turn(qx: float, qy: float) -> bool:
            return not self._hit(self._sweep("turn", qx, qy, st.yaw_from, st.yaw_to))

        def free_body(qx: float, qy: float, side: float) -> bool:
            return not self._hit(self._sweep("body", qx, qy, st.u, side=side))

        spot = find_spot(free_turn, free_body, st.x, st.y, st.u, self.p.rotate_guard_step_m,
                         limit, back_max=st.s, back_way=False)
        if spot is None:
            return self._hold_fix(g, now, pose, "no_spot")
        fx.turn_to = st.yaw_to
        if isinstance(g, Move) and st.kind == "corner":
            past = line.point_at(min(line.length, st.s + 0.05))
            fx.s_after = g.route.project(past, s_min=g.s)[0]
        if spot.d <= 0.0:
            s_q = st.s + spot.d
            pts = line.sample(0.0, s_q, self.p.path_step_m) if s_q > 0.01 else []
        else:
            pts = [*line.sample(0.0, st.s, self.p.path_step_m), (spot.x, spot.y)]
        log = self._glog(g, f"kind=shift site={fx.site} d={spot.d:+.3f} spot={_xy((spot.x, spot.y))}")
        if len(pts) < 2:
            return [log] + self._turn_here(g, now, pose)
        poses = poses_along(pts, st.u, self.p.path_step_m)
        length = Polyline(pts).length
        return [log] + self._send_fix_path(g, now, poses, reverse=False, free_heading=True,
                                           phase=GO, allowance=length / 0.03 + 8.0)

    # ---- 옮기기 경로 보내기와 결과 ----
    def _send_fix_path(self, g, now: float, poses, reverse: bool, free_heading: bool, phase: str,
                       allowance: float) -> list:
        fx = g.fix
        self._seq += 1
        fx.seq, fx.phase, fx.phase_since, fx.allowance = self._seq, phase, now, allowance
        if phase == GO:
            g.fixes += 1
        if fx.held:
            self._unblock_fix(g)
        self._nav_running = True
        self._nav_live[fx.seq] = math.inf
        return [SendPath(fx.seq, poses, final_goal=True, reverse=reverse, free_heading=free_heading)]

    def _fix_result(self, g, now: float, pose, outcome: str) -> list:
        fx = g.fix
        if outcome != "succeeded" or pose is None:
            return self._hold_fix(g, now, pose, f"{fx.phase}_{outcome}")
        if fx.phase == GO:
            if fx.kind in ("start", "nav_start"):
                return self._resume_fix(g, now, pose)
            return self._turn_here(g, now, pose)
        if fx.kind == "end":
            if math.dist(pose[:2], g.target[:2]) <= self.p.arrival_tolerance_m:
                g.fix = None
                self._unblock_fix(g)
                return [self._glog(g, "kind=done site=" + fx.site)] + self._arrive(g)
            return self._hold_fix(g, now, pose, "far_from_target")
        return self._resume_fix(g, now, pose)

    def _turn_here(self, g, now: float, pose) -> list:
        """앞 자리 옮기기: 실제로 선 자세에서 회전 영역을 다시 보고 돈다."""
        fx = g.fix
        x, y, yaw = (float(v) for v in pose[:3])
        b = fx.turn_to
        if self._hit(self._sweep("turn", x, y, yaw, b)):
            return self._hold_fix(g, now, pose, "turn_blocked")
        diff = abs(math.remainder(b - yaw, math.tau))
        if diff <= self.p.rotate_guard_goal_yaw_rad:
            fx.phase = TURN
            return self._fix_result(g, now, pose, "succeeded")
        return self._send_fix_path(g, now, [(x, y, b)], reverse=False, free_heading=False,
                                   phase=TURN, allowance=diff / 0.5 + 6.0)

    def _resume_fix(self, g, now: float, pose) -> list:
        fx = g.fix
        g.fix = None
        self._unblock_fix(g)
        cmds = [self._glog(g, "kind=done site=" + fx.site)]
        if isinstance(g, Move):
            if fx.s_after is not None:
                g.s_floor = max(g.s_floor, fx.s_after)
            return cmds + self._send_rest(g, now, pose)
        return cmds + self._send_goal(g, now, pose, skip_disc=fx.kind != "nav_start")

    def _arrive(self, g) -> list:
        self._active = None
        self._rest = IDLE
        self._attempts, self._attempt_origin = 0, None
        return [Finish(g.goal_id, True, "")] + self._end_active("", stop=True)

    # ---- 자리 없음 · 실패: 서서 BLOCKED, block_clear_s마다 다시 본다 ----
    def _hold_fix(self, g, now: float, pose, why: str) -> list:
        fx = g.fix
        first = not fx.held
        fx.phase, fx.phase_since, fx.held = HOLD, now, True
        cmds: list = []
        if first:
            cmds.append(self._glog(g, f"kind=no_spot site={fx.site} why={why} at={_xy(pose)}"))
        if pose is not None:
            self._mark_blocked(pose)
        self._ahead_point = fx.hit if self._hit(fx.hit) else None
        if isinstance(g, Move):
            if g.blocked_since is None:
                g.blocked_since = now
        else:
            NavGoals.mark_blocked(g, None if pose is None else (float(pose[0]), float(pose[1])))
        return cmds + self._stop_motion(g)

    def _unblock_fix(self, g) -> None:
        fx = g.fix
        if fx is not None:
            fx.held = False
        self._blocked, self._clear_since, self._blocked_points = False, None, None
        self._ahead_point = None
        if isinstance(g, Move):
            g.blocked_since = None
        else:
            g.blocked = False

    # ---- 넓힌 앞길 검사(B)의 Nav2 goal 다리: 받은 계획을 따라 몸 모양으로 본다 ----
    def _nav_ahead_on(self, g) -> bool:
        return (self.p.ahead_stop and self.p.ahead_footprint and self.p.ahead_all_legs
                and isinstance(g, NavGoal) and g.target_id not in self._skip_ids())

    def _watch_nav_ahead(self, now: float, g, pose) -> list:
        if (not self._nav_ahead_on(g) or pose is None or g.fix is not None
                or not hasattr(self._seen, "lethal_in") or g.plan is None):
            return []
        if not g.ahead_stopped and g.plan_seq != g.seq:
            return []
        line = g.plan
        s0 = line.project(pose[:2])[0]
        s1 = min(line.length, s0 + self.p.ahead_stop_m)
        n = max(1, math.ceil((s1 - s0) / self.p.block_sample_m - 1e-9))
        poses = []
        for i in range(n + 1):
            d = s0 + (s1 - s0) * i / n
            px, py = line.point_at(d)
            poses.append((px, py, line.heading_at(d)))
        hit = self._seen.lethal_in([self._body_at(q) for q in poses], self.p.ahead_margin_m,
                                   [(q[0], q[1]) for q in poses])
        here = (float(pose[0]), float(pose[1]))
        if not g.ahead_stopped:
            if hit is None:
                return []
            g.ahead_stopped, g.clear_since = True, None
            NavGoals.mark_blocked(g, here)
            self._ahead_point = (float(hit[1][0]), float(hit[1][1]))
            return ([Log("info", f"AHEAD_STOP leg={g.target_id} hit={_xy(self._ahead_point)}")]
                    + self._goals.stop())
        if hit is not None:
            g.clear_since = None
            return []
        if g.clear_since is None:
            g.clear_since = now
        if now - g.clear_since < self.p.block_clear_s:
            return []
        g.ahead_stopped, g.blocked, self._ahead_point = False, False, None
        return self._send_goal(g, now, pose)
