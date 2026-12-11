# ---- 회전 안전(rotate_guard) 믹스인: 제자리로 돌 자리를 미리 보고, 막혔으면 곧게 옮긴 뒤 돈다 ----
# 설계: docs/rotate_safe_design_2026-12-10.md
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from itertools import pairwise

from pode_fsm.commands import CancelNav, SendPath
from pode_fsm.geometry import Point, Polyline, joined_rest, poses_along, poses_backing
from pode_fsm.loc_trust import Log
from pode_fsm.nav_goal import NavGoal, NavGoals
from pode_fsm.records import Move
from pode_fsm.results import IDLE, Finish
from pode_fsm.sweep import Site, Spot, _carrot, find_spot, turn_sites

STOP, GO, TURN, HOLD = "stop", "go", "turn", "hold"
AIM = "aim"  # GO 길 첫 방향으로 제자리에서 돌기(GO 앞)
_PASS_M = 0.02  # 회전 자리를 이만큼 지나면 본 것으로 친다
_NO_PLAN_S = 2.0  # Nav2 goal을 보낸 뒤 이만큼 계획이 없으면 기록(no_plan)
_PLAN_END_M = 0.10  # 받은 계획의 끝이 goal에서 이만큼 안이어야 그 goal의 계획으로 받는다
_WAY_STEP_M = 0.01  # 옮기는 길 감시 표본 간격(곧은 길 자리 찾기와 같음)
_BEND_TOL_M = 0.01  # 옮기는 길을 곧은 조각으로 끊을 때, 조각에서 이 안의 계획 점은 꺾는 점으로 치지 않는다
_PIECE_MIN_M = 0.01  # 지금 자리에서 이보다 가까운 조각 끝은 건너뛴다
_LOOP_SEEN = 2  # 옮기기 기억: 지금 자세와 맞는 앞선 계획 자세가 이만큼 있으면 맴돎(팀원 코드 [LOOP DETECTED]와 같음)


SWEPT_DETAIL = "ROTATE_SWEPT"  # RobotState.detail 사유 글 머리: 쓸기 검사 때문에 자리 없이 섰다(관제 clean_swept_skip_after)


def guard_detail(text: str) -> str | None:
    """ROTATE_GUARD no_spot 줄로 RobotState.detail을 정한다. why=swept면 `ROTATE_SWEPT leg=<다리>`,
    다른 까닭의 no_spot이면 ""(앞서 실은 ROTATE_SWEPT를 지움), 그 밖의 줄이면 None(그대로 둠)."""
    words = text.split()
    if words[:2] != ["ROTATE_GUARD", "kind=no_spot"]:
        return None
    leg = next((w for w in words if w.startswith("leg=")), "")
    return f"{SWEPT_DETAIL} {leg}" if "why=swept" in words and leg else ""


def with_guard_detail(detail: tuple[str, float], text: str, now: float, hold_s: float) -> tuple[str, float]:
    """노드의 (detail 글, 끝 시각)에 이 로그 줄을 반영한다. 아직 살아 있는 다른 사유 글(명령 유실,
    시작 자세 복구 등)은 덮어쓰지도 지우지도 않는다: 그 사이의 쓸기 검사 멈춤은 관제가 세지 않는다."""
    d = guard_detail(text)
    other_live = bool(detail[0]) and not detail[0].startswith(SWEPT_DETAIL) and now < detail[1]
    if d:
        return detail if other_live else (d, now + hold_s)
    if d == "" and detail[0].startswith(SWEPT_DETAIL):
        return "", -math.inf
    return detail


def swept_while_blocked(detail: tuple[str, float], blocked: bool) -> tuple[str, float]:
    """쓸기 검사 사유 글은 그 막힘 동안만 싣는다: BLOCKED가 아니면 지운다(다른 사유 글은 그대로).
    풀린 뒤 hold_s 안에 다른 까닭으로 다시 서도 관제가 쓸기 검사 멈춤으로 세지 않게."""
    if not blocked and detail[0].startswith(SWEPT_DETAIL):
        return "", -math.inf
    return detail


class SweptHit(tuple):
    """기존 회전 검사는 통과했는데 직사각형 몸 쓸기 검사(rotate_guard_swept)가 막은 칸(지도 프레임 점)."""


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
    way: Polyline | None = None  # go 단계에서 보낸 곧은 길(감시용)
    way_yaw: float | None = None  # 그 길에서 몸 방향(None이면 길 방향)
    way_side: float = 1.0  # 가는 쪽(+1 앞, -1 뒤)
    turn_to: float | None = None  # 앞 자리(corner · end)에서 돌 방향
    aim_to: float | None = None  # AIM: 다음 곧은 조각 방향
    ends: list = field(default_factory=list)  # 남은 곧은 조각 끝(꺾는 점들과 옮길 자리)
    why: str = ""  # 마지막으로 서서 BLOCKED가 된 까닭(기록)
    aims: int = 0  # 지금 조각 앞에서 보낸 AIM 수(돌아도 안 맞으면 끝없이 돌지 않게)
    s_after: float | None = None  # 고정 경로 꺾임: 이어 갈 때 진행 위치 하한(경로 s)
    held: bool = False
    attempt: list | None = None  # 옮기기 기억: 지금 옮기기 [시작 자세, 옮겨 갈 자세, 실패](g.fix_tries의 한 항목)
    move_from: tuple | None = None  # 옮기기 기억: 첫 경로를 보낼 때 방문으로 적을 시작 자세(보내면 비움)


def _yaw_text(v: float | None) -> str:
    return "disc" if v is None else f"{v:.2f}"


def _xy(p: Sequence[float] | None) -> str:
    return "none" if p is None else f"({float(p[0]):.3f},{float(p[1]):.3f})"


def _upto(line: Polyline, s1: float) -> list[Point]:
    """line의 처음부터 s1까지(꼭짓점을 지킴: 고르게 다시 뽑으면 꺾는 점이 깎인다)."""
    out, s = [line.points[0]], 0.0
    for a, b in pairwise(line.points):
        d = math.dist(a, b)
        if s + d >= s1:
            out.append(line.point_at(s1))
            break
        s += d
        out.append(b)
    return out


def _seg_dist(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    f = 0.0 if n <= 0.0 else min(1.0, max(0.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
    return math.dist(p, (ax + f * dx, ay + f * dy))


def _bends(pts: Sequence[Point], tol: float = _BEND_TOL_M) -> list[Point]:
    """곧은 조각들의 꼭짓점(처음 · 꺾는 점들 · 끝). 계획 점이 조각에서 tol 안이면 한 조각으로 친다(Douglas-Peucker)."""
    if len(pts) <= 2:
        return list(pts)
    keep, todo = {0, len(pts) - 1}, [(0, len(pts) - 1)]
    while todo:
        i, j = todo.pop()
        far, k = max(((_seg_dist(pts[m], pts[i], pts[j]), m) for m in range(i + 1, j)), default=(0.0, -1))
        if far > tol:
            keep.add(k)
            todo += [(i, k), (k, j)]
    return [pts[m] for m in sorted(keep)]


class RotateGuard:
    _guard_blind = None  # costmap · tf를 몰라 보지 못한 질의를 한 goal(기록 전)
    _swept_skip = False  # 참이면 쓸기 검사를 빼고 본다(자리 없음이 쓸기 검사 때문인지 가릴 때만)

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
            v = False
        elif op == "body":  # 곧은 길 표본 사이(0.01 m)를 덮으려고 여유에 0.005를 더한다
            v = q("body", x, y, a, 0.0, self.p.rotate_guard_margin_m + 0.005, 0.0, True, side)
        else:
            v = q(op, x, y, a, b, self.p.rotate_guard_margin_m, self.p.rotate_guard_extra_rad)
            if v is None and self.p.rotate_guard_swept and not self._swept_skip:
                v = self._swept(q, op, x, y, a, b)
        if v is False and self._guard_blind is None:
            self._guard_blind = self._active
        return v

    def _swept(self, q, op: str, x: float, y: float, a: float, b: float):
        """기존 검사(turn · disc)를 통과한 회전에 더하는 직사각형 몸 쓸기 검사. 걸리면 SweptHit."""
        p = self.p
        half = 0.5 * p.rotate_guard_body_length_m
        body = (p.rotate_guard_body_x_m - half, p.rotate_guard_body_x_m + half,
                0.5 * p.rotate_guard_body_width_m, p.rotate_guard_swept_step_rad)
        if op == "turn":
            w = q("rect_turn", x, y, a, b, p.rotate_guard_swept_clear_m, p.rotate_guard_swept_jitter_rad,
                  body=body)
        else:
            w = q("rect_disc", x, y, 0.0, 0.0, p.rotate_guard_swept_clear_m, 0.0, body=body)
        return SweptHit((float(w[0]), float(w[1]))) if self._hit(w) else w

    # ---- 옮기기 기억(rotate_guard_fix_memory) · 기록만 하는 셈 ----
    def _counts_on(self) -> bool:
        return self.p.rotate_guard_swept or self.p.rotate_guard_fix_memory

    def _count_fix(self, g, site: str) -> list:
        g.fixes += 1
        return [self._glog(g, "fix_n", site, f"n={g.fixes}")] if self._counts_on() else []

    @staticmethod
    def _same_pose(p, a: Sequence[float], b: Sequence[float]) -> bool:
        """자리 ±rotate_guard_memory_xy_m, 방향 ±rotate_guard_memory_yaw_rad 안이면 같은 자세."""
        return (math.dist(a[:2], b[:2]) <= p.rotate_guard_memory_xy_m
                and abs(math.remainder(float(a[2]) - float(b[2]), math.tau)) <= p.rotate_guard_memory_yaw_rad)

    def _remember_start(self, g, pose) -> None:
        """멈춘 자세에서 옮기기를 계획하기 전: 이 자세에서 떠났던 옮기기는 되돌아왔으니 실패로 친다."""
        here = tuple(float(v) for v in pose[:3])
        for t in g.fix_tries:
            if self._same_pose(self.p, t[0], here):
                t[2] = True

    def _start_move(self, g, pose, target: tuple[float, float, float]) -> None:
        """옮겨 갈 자리를 정했을 때(기억을 켰을 때만): [시작 자세, 옮겨 갈 자세, 실패]를 적고, 시작 자세를
        첫 옮기기 경로를 실제로 보낼 때(_send_fix_path) 맴돎을 보도록 넘긴다."""
        if not self.p.rotate_guard_fix_memory:
            return
        here = tuple(float(v) for v in pose[:3])
        g.fix.attempt = [here, target, False]
        g.fix_tries.append(g.fix.attempt)
        g.fix.move_from = here

    def _visit(self, g, now: float) -> list | None:
        """이 옮기기의 첫 경로(AIM · GO · TURN)를 실제로 보내기 직전. 시작 자세와 같은 앞선 방문(실제로 경로를 보낸
        옮기기의 시작 자세)이 _LOOP_SEEN개 이상이면 맴돎: 보내지 않고 서서 BLOCKED, 이 다리는 더 옮기지 않는다.
        아니면 방문으로 적는다. 경로를 보내지 못하고 끝난 옮기기(AIM 앞 막힘, 서서 다시 보니 빔)는 적지 않는다."""
        fx = g.fix
        here, fx.move_from = fx.move_from, None
        if here is None:
            return None
        if sum(self._same_pose(self.p, s, here) for s in g.fix_seen) >= _LOOP_SEEN:
            g.fix_looped = True
            return self._hold_fix(g, now, here, "loop")
        g.fix_seen.append(here)
        return None

    def _find_spot(self, g, free_turn, free_body, x: float, y: float, u: float, limit: float,
                   **kw) -> tuple[Spot | None, list, bool]:
        """find_spot에 옮기기 기억(실패한 옮겨 갈 자세는 건너뜀)을 씌운다. (자리, 기록, 쓸기 검사 때문에 자리 없음)."""
        skipped: list = []

        def turn_ok(qx: float, qy: float) -> bool:
            if any(t[2] and self._same_pose(self.p, t[1], (qx, qy, u)) for t in g.fix_tries):
                if not skipped and free_turn(qx, qy):
                    skipped.append((qx, qy))
                return False
            return free_turn(qx, qy)

        step = self.p.rotate_guard_step_m
        spot = find_spot(turn_ok, free_body, x, y, u, step, limit, **kw)
        notes = [self._glog(g, "memory_skip", g.fix.site, f"at={_xy(skipped[0])}")] if skipped else []
        swept = False
        if spot is None and self.p.rotate_guard_swept:
            self._swept_skip = True
            try:
                swept = find_spot(turn_ok, free_body, x, y, u, step, limit, **kw) is not None
            finally:
                self._swept_skip = False
        return spot, notes, swept

    @staticmethod
    def _hit(v) -> bool:
        return v is not None and v is not False

    def _glog(self, g, kind: str, site: str | None, text: str = "") -> Log:
        where = f" site={site}" if site else ""
        tail = f" {text}" if text else ""
        return Log("info", f"ROTATE_GUARD kind={kind}{where} leg={g.target_id}{tail}")

    def _note_once(self, g, kind: str, site: str | None = None) -> list:
        if kind in g.guard_notes:
            return []
        g.guard_notes.add(kind)
        return [self._glog(g, kind, site)]

    def _blind_notes(self) -> list:
        b, self._guard_blind = self._guard_blind, None
        return [] if b is None or not hasattr(b, "guard_notes") else self._note_once(b, "no_costmap")

    def _still(self, speed) -> bool:
        lin, ang = speed
        return abs(lin) < self.p.stopped_speed_mps and abs(ang) < self.p.stopped_turn_rps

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
        return self._begin_fix(g, now, st, hit, nav=False, pose=pose)

    # ---- Nav2 goal 보내기(모든 NavGoal 보내기가 여기를 지난다): 출발 자리 한 바퀴 검사(R4) ----
    def _send_goal(self, g: NavGoal, now: float, pose: Sequence[float] | None,
                   skip_disc: bool = False) -> list:
        if g.fix is not None:  # 옮기기 중에는 보내지 않는다(끝나면 _resume_fix가 보낸다)
            return []
        g.plan, g.plan_seq, g.sites = None, 0, []
        g.ahead_stopped, g.clear_since, g.sent_at = False, None, now
        if self._guard_on(g) and not skip_disc and pose is not None:
            hit = self._sweep("disc", float(pose[0]), float(pose[1]))
            if self._hit(hit):
                st = Site("nav_start", 0.0, float(pose[0]), float(pose[1]), float(pose[2]),
                          float(pose[2]), float(pose[2]))
                return self._begin_fix(g, now, st, hit, nav=True, pose=pose)
        return self._goals.send(g, now, pose)

    # ---- Nav2 계획 받기(노드의 plan 구독) ----
    def nav_plan(self, points: Sequence[Sequence[float]]) -> None:
        g = self._active
        if not isinstance(g, NavGoal) or g.seq == 0 or g.fix is not None or g.ahead_stopped:
            return
        if not (self._guard_on(g) or self._nav_ahead_on(g)) or not points:
            return
        pts = [(float(p[0]), float(p[1])) for p in points]
        # 앞 goal의 늦은 계획은 끝이 이 goal 자리가 아니다
        if math.dist(pts[-1], (float(g.target[0]), float(g.target[1]))) > _PLAN_END_M:
            return
        g.plan, g.plan_seq = Polyline(pts), g.seq
        g.sites = (self._sites_of(pts, None, float(g.target[2]), nav=True)
                   if self._guard_on(g) else [])

    # ---- 옮기기 시작: 달리던 것을 취소하고 멈추기를 기다린다 ----
    def _begin_fix(self, g, now: float, st: Site, hit, nav: bool, pose=None, label: str = "") -> list:
        if not label:
            label = {"start": "R1", "corner": "R2", "end": "R3", "nav_start": "R4"}[st.kind]
            if nav and st.kind in ("start", "corner", "end"):
                label = {"start": "R7", "corner": "R5", "end": "R6"}[st.kind]
        fx = TurnFix(st.kind, label, STOP, now, hit=hit)
        g.fix = fx
        # 옮기기는 종류(서서 다시 보니 빔 · 이미 지난 자리 · 옮겨 돎)와 상관없이 다리마다 rotate_guard_max_fixes번까지
        counted = self._count_fix(g, label)
        r = self._recovery
        if r is not None and r.backup_seq is None:
            # 기다림 · 다시 주행 단계의 복구는 접는다: 옮기는 동안 그 시간이 흘러 옮긴 뒤 보낸 길을 끊지 않게.
            # 접은 복구의 시도 횟수는 돌려준다(남으면 새 복구를 막는다). 되풀이는 옮기기 횟수가 막는다
            self._recovery = None
            self._refund_attempt()
        to = _yaw_text(st.yaw_to if st.kind != "nav_start" else None)
        cmds: list = [self._glog(g, "blocked", label, f"at={_xy((st.x, st.y))} from={st.yaw_from:.2f} "
                                                      f"to={to} hit={_xy(hit)}")]
        if isinstance(hit, SweptHit):
            cmds.append(self._glog(g, "swept", label, f"at={_xy((st.x, st.y))} hit={_xy(hit)} was=blocked"))
        cmds += counted
        stop = self._no_more_fixes(g)
        if stop:
            return cmds + self._hold_fix(g, now, pose, stop)
        return cmds + self._stop_motion(g)

    def _no_more_fixes(self, g) -> str:
        """이 다리에서 더 옮기지 않는 까닭: 상한을 넘음(max_fixes), 맴돎으로 섰음(loop, 옮기기 기억), 아니면 ""."""
        if g.fixes > self.p.rotate_guard_max_fixes:
            return "max_fixes"
        return "loop" if g.fix_looped else ""

    def _over_fixes(self, g) -> tuple[list, str]:
        """옮길 자리를 찾기 전: 서 있다가(HOLD) 다시 옮기는 것도 새 옮기기로 센다. (기록, 더 옮기지 않는 까닭)."""
        notes = self._count_fix(g, g.fix.site) if g.fix.held else []
        return notes, self._no_more_fixes(g)

    def _r7_fix(self, g, now: float, pose, b: float, hit) -> list:
        st = Site("start", 0.0, float(pose[0]), float(pose[1]), float(pose[2]), b, float(pose[2]))
        return self._begin_fix(g, now, st, hit, nav=self._is_nav(g), pose=pose, label="R7")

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
        cmds = self._guard_step(now, g, pose, speed)
        return self._blind_notes() + cmds

    def _guard_step(self, now: float, g, pose, speed) -> list:
        fx = g.fix
        if fx is None:
            r = self._recovery  # 후진 중에는 새로 보지 않는다(후진이 끝나면 보낼 때 본다)
            if not self._guard_on(g) or (r is not None and r.backup_seq is not None):
                return []
            return self._guard_scan(now, g, pose, speed)
        wait = self.p.retreat_stop_wait_s
        if fx.phase == STOP:
            # 몸이 섰을 때만 계획한다. 취소 결과가 오지 않으면 wait 뒤에는 결과 없이 간다
            if pose is None:
                return []
            if self._still(speed) and (not self._driving(now) or now - fx.phase_since > wait):
                return self._plan_fix(g, now, pose)
            if now - fx.phase_since > 3.0 * wait:
                return self._hold_fix(g, now, pose, "not_stopped")
            return []
        if fx.phase in (GO, TURN, AIM):
            if now - fx.phase_since > fx.allowance:
                return self._hold_fix(g, now, pose, f"{fx.phase}_timeout")
            hit = self._fix_way_hit(fx, pose)
            if self._hit(hit):
                fx.hit = hit
                return self._hold_fix(g, now, pose, f"{fx.phase}_blocked", hit)
            return []
        if (fx.phase == HOLD and pose is not None and self._still(speed)
                and now - fx.phase_since >= self.p.block_clear_s):
            fx.phase_since = now
            return self._plan_fix(g, now, pose)
        return []

    def _fix_way_hit(self, fx: TurnFix, pose):
        """옮기는 동안 남은 길(go: 몸 모양, turn: 남은 회전 영역)에 새로 걸린 칸."""
        if pose is None:
            return None
        x, y, yaw = (float(v) for v in pose[:3])
        if fx.phase == TURN:
            return None if fx.turn_to is None else self._sweep("turn", x, y, yaw, fx.turn_to)
        if fx.phase == AIM:
            return None if fx.aim_to is None else self._sweep("turn", x, y, yaw, fx.aim_to)
        line = fx.way
        if line is None or line.length <= 0.0:
            return None
        s0 = line.project((x, y))[0]
        s1 = min(line.length, s0 + self.p.ahead_stop_m)
        n = max(1, math.ceil((s1 - s0) / _WAY_STEP_M - 1e-9))  # 끝을 지나도 끝 자리는 본다
        for k in range(1, n + 1):
            s = min(s1, s0 + k * _WAY_STEP_M)
            qx, qy = line.point_at(s)
            a = fx.way_yaw if fx.way_yaw is not None else line.heading_at(s)
            hit = self._sweep("body", qx, qy, a, side=fx.way_side)
            if self._hit(hit):
                return hit
        return None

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
            if isinstance(g, NavGoal) and g.seq != 0 and not g.ahead_stopped:
                notes = (self._note_once(g, "no_plan", "R5") if now - g.sent_at >= _NO_PLAN_S else [])
                return notes + self._r7_blind(now, g, pose, speed)
            return []
        line, s_now = got
        found = self._blocked_site(g.sites, s_now, self.p.rotate_guard_look_m)
        if found is not None:
            st, hit = found
            return self._begin_fix(g, now, st, hit, nav=self._is_nav(g), pose=pose)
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

    def _r7_blind(self, now: float, g, pose, speed) -> list:
        """계획을 받기 전 R7: 제자리로 돌고 있으면 도는 쪽으로 앞으로 돌 만큼(각속도 x 1.5 s, 0.5 ~ 3 rad)을 본다."""
        lin, ang = speed
        if abs(lin) >= self.p.stopped_speed_mps or abs(ang) < self.p.stopped_turn_rps:
            return []
        x, y, yaw = (float(v) for v in pose[:3])
        b = yaw + math.copysign(min(3.0, max(0.5, abs(ang) * 1.5)), ang)
        hit = self._sweep("turn", x, y, yaw, b)
        return self._r7_fix(g, now, pose, b, hit) if self._hit(hit) else []

    # ---- 멈춘 실제 자세에서 옮길 자리 정하기 ----
    def _plan_fix(self, g, now: float, pose) -> list:
        fx = g.fix
        if self.p.rotate_guard_fix_memory:
            self._remember_start(g, pose)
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
        notes, stop = self._over_fixes(g)
        if stop:
            return notes + self._hold_fix(g, now, pose, stop)

        def free_body(qx: float, qy: float, side: float) -> bool:
            return not self._hit(self._sweep("body", qx, qy, yaw, side=side))

        spot, skip, swept = self._find_spot(g, free_turn, free_body, x, y, yaw,
                                            self.p.rotate_guard_shift_max_m)
        notes += skip
        if spot is None:
            return notes + self._hold_fix(g, now, pose, "no_spot", swept=swept)
        self._start_move(g, pose, (spot.x, spot.y, yaw))
        return notes + self._go_straight(g, now, pose, spot, free_body)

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
        fx = g.fix
        fx.way, fx.way_yaw, fx.way_side = Polyline(pts), yaw, sign
        log = self._glog(g, "shift", fx.site, f"d={spot.d:+.3f} spot={_xy((spot.x, spot.y))}")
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
        notes, stop = self._over_fixes(g)
        if stop:
            return notes + self._hold_fix(g, now, pose, stop)
        limit = self.p.rotate_guard_shift_max_m
        if st.kind == "end":  # 돈 뒤에도 도착 허용 안에 들어야 한다(0.05는 앞 경로 목표 확인 xy 허용)
            limit = min(limit, max(0.0, self.p.arrival_tolerance_m - 0.05))

        def free_turn(qx: float, qy: float) -> bool:
            return not self._hit(self._sweep("turn", qx, qy, st.yaw_from, st.yaw_to))

        def free_body(qx: float, qy: float, side: float) -> bool:
            return not self._hit(self._sweep("body", qx, qy, st.u, side=side))

        spot, skip, swept = self._find_spot(g, free_turn, free_body, st.x, st.y, st.u, limit,
                                            back_max=st.s, back_way=False)
        notes += skip
        if spot is None:
            return notes + self._hold_fix(g, now, pose, "no_spot", swept=swept)
        self._start_move(g, pose, (spot.x, spot.y, st.u))
        fx.turn_to = st.yaw_to
        if isinstance(g, Move) and st.kind == "corner":
            past = line.point_at(min(line.length, st.s + 0.05))
            fx.s_after = g.route.project(past, s_min=g.s)[0]
        if spot.d <= 0.0:
            s_q = st.s + spot.d
            pts = _upto(line, s_q) if s_q > 0.01 else []
        else:
            pts = [*_upto(line, st.s), (spot.x, spot.y)]
        log = self._glog(g, "shift", fx.site, f"d={spot.d:+.3f} spot={_xy((spot.x, spot.y))}")
        if len(pts) < 2:
            return notes + [log] + self._turn_here(g, now, pose)
        fx.ends = _bends(pts)[1:]
        return notes + [log] + self._next_piece(g, now, pose)

    # ---- 옮기는 길(앞 자리): 꺾는 점마다 끊어 "제자리 돌기(AIM) → 곧은 조각(GO)"을 차례로 보낸다 ----
    # RPP는 rotate_to_heading_min_angle 아래에서 돌며 나아가 호를 그리고, GO 길 감시는 몸이 길 위에 있다고 본다
    # (12-10 cartq 두 번 접촉). 곧은 조각만 보내면 꺾는 점에서 호가 생기지 않고, 도는 자리마다 회전 영역을 본다.
    def _next_piece(self, g, now: float, pose, after_aim: bool = False) -> list:
        """after_aim: 방금 돈 뒤라면 목표 확인 yaw 안의 남은 차이는 다시 돌지 않는다(같은 자리 되풀이 방지)."""
        fx = g.fix
        x, y, yaw = (float(v) for v in pose[:3])
        while fx.ends and math.dist((x, y), fx.ends[0]) < _PIECE_MIN_M:
            fx.ends.pop(0)
            fx.aims = 0  # 다음 조각의 AIM 수는 처음부터
        if not fx.ends:
            return self._go_done(g, now, pose)
        end = fx.ends[0]
        head = math.atan2(end[1] - y, end[0] - x)
        diff = abs(math.remainder(head - yaw, math.tau))
        limit = self.p.rotate_guard_aim_rad
        if after_aim:
            limit = max(limit, self.p.rotate_guard_goal_yaw_rad)
        if diff > limit:
            if after_aim and fx.aims >= 2:  # 두 번 돌고도 조각 방향이 안 맞으면 선다
                return self._hold_fix(g, now, pose, "aim_unsettled")
            hit = self._sweep("turn", x, y, yaw, head)
            if self._hit(hit):
                fx.hit = hit
                return self._hold_fix(g, now, pose, "aim_blocked", hit)
            fx.aim_to, fx.aims = head, fx.aims + 1
            return self._send_fix_path(g, now, [(x, y, head)], reverse=False, free_heading=False,
                                       phase=AIM, allowance=diff / 0.5 + 6.0)
        return self._send_piece(g, now, pose)

    def _send_piece(self, g, now: float, pose) -> list:
        """실제 자리에서 다음 조각 끝까지 곧은 길(GO). 감시(_fix_way_hit)는 이 조각을 몸 모양으로 본다."""
        fx = g.fix
        here = (float(pose[0]), float(pose[1]))
        end = fx.ends[0]
        head = math.atan2(end[1] - here[1], end[0] - here[0])
        pts = [here, end]
        fx.way, fx.way_yaw, fx.way_side, fx.aims = Polyline(pts), None, 1.0, 0
        return self._send_fix_path(g, now, poses_along(pts, head, self.p.path_step_m), reverse=False,
                                   free_heading=True, phase=GO, allowance=fx.way.length / 0.03 + 8.0)

    def _go_done(self, g, now: float, pose) -> list:
        if g.fix.kind in ("start", "nav_start"):
            return self._resume_fix(g, now, pose)
        return self._turn_here(g, now, pose)

    # ---- 옮기기 경로 보내기와 결과 ----
    def _send_fix_path(self, g, now: float, poses, reverse: bool, free_heading: bool, phase: str,
                       allowance: float) -> list:
        loop = self._visit(g, now)
        if loop is not None:
            return loop
        fx = g.fix
        self._seq += 1
        fx.seq, fx.phase, fx.phase_since, fx.allowance = self._seq, phase, now, allowance
        if fx.held:
            self._unblock_fix(g)
        self._nav_running = True
        self._nav_live[fx.seq] = math.inf
        # guard가 있는 경로는 노드가 기록용 토픽(rotate_guard/path)으로도 낸다: bag으로 보낸 길을 확인한다
        return [self._glog(g, "path", fx.site, f"phase={phase} seq={fx.seq} n={len(poses)} "
                                               f"end={_xy(poses[-1])}"),
                SendPath(fx.seq, poses, final_goal=True, reverse=reverse, free_heading=free_heading,
                         guard=phase)]

    def _fix_result(self, g, now: float, pose, outcome: str) -> list:
        fx = g.fix
        if outcome != "succeeded" or pose is None:
            return self._hold_fix(g, now, pose, f"{fx.phase}_{outcome}")
        if fx.phase == AIM:
            # 선 실제 자리에서 조각 끝 방향을 다시 본다(바뀌었으면 그 방향도 회전 영역을 보고 돈다)
            fx.aim_to = None
            return self._next_piece(g, now, pose, after_aim=True)
        if fx.phase == GO:
            if fx.ends:
                fx.ends.pop(0)
            return self._next_piece(g, now, pose)
        if fx.kind == "end":
            if math.dist(pose[:2], g.target[:2]) <= self.p.arrival_tolerance_m:
                g.fix = None
                self._unblock_fix(g)
                return [self._glog(g, "done", fx.site)] + self._arrive(g)
            return self._hold_fix(g, now, pose, "far_from_target")
        return self._resume_fix(g, now, pose)

    def _turn_here(self, g, now: float, pose) -> list:
        """앞 자리 옮기기: 실제로 선 자세에서 회전 영역을 다시 보고 돈다."""
        fx = g.fix
        x, y, yaw = (float(v) for v in pose[:3])
        b = fx.turn_to
        hit = self._sweep("turn", x, y, yaw, b)
        if self._hit(hit):
            return self._hold_fix(g, now, pose, "turn_blocked", hit)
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
        cmds = [self._glog(g, "done", fx.site)]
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
    def _hold_fix(self, g, now: float, pose, why: str, hit=None, swept: bool = False) -> list:
        """hit이 SweptHit이거나 swept가 참(쓸기 검사만 아니면 자리가 있었음)이면 까닭을 why=swept로 남긴다."""
        fx = g.fix
        was = why
        if swept or isinstance(hit, SweptHit):
            why = "swept"
        first = not fx.held or why != fx.why  # 서 있는 동안 까닭이 바뀌면(예: max_fixes) 다시 남긴다
        # 보낸 옮기기 경로는 버린다: 늦게 온 그 결과(성공 포함)가 HOLD를 풀지 못하게
        fx.phase, fx.phase_since, fx.held, fx.seq, fx.why = HOLD, now, True, -1, why
        fx.aim_to, fx.ends, fx.aims = None, [], 0
        if fx.attempt is not None:  # 옮기기 기억: 진행 중이던 옮기기는 실패
            fx.attempt[2] = True
            fx.attempt = None
        fx.move_from = None  # 경로를 보내지 못한 옮기기는 방문이 아니다
        cmds: list = []
        if first:
            if why == "swept":
                cmds.append(self._glog(g, "swept", fx.site, f"at={_xy(pose)} hit={_xy(hit)} was={was}"))
            cmds.append(self._glog(g, "no_spot", fx.site, f"why={why} at={_xy(pose)}"))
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
