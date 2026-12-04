# ---- Pode 상태 기계 본체 PodeFsm, ROS 없이 판단만 한다 ----
from __future__ import annotations

import math
from collections.abc import Hashable, Sequence

from pode_fsm.backup import FAILED, CancelBackUp, reason_of
from pode_fsm.commands import (
    CancelNav,
    ClearCostmap,
    LimitSpeed,
    SendPath,
)
from pode_fsm.geometry import Point, Polyline, Pose, joined_rest, poses_along
from pode_fsm.local_yield import NO_PRIORITY, Peer
from pode_fsm.nav_goal import MODE_NAV_GOAL, MODES, NavGoal, NavGoals
from pode_fsm.nav_moves import NavGoalMoves
from pode_fsm.obstacle_watch import ObstacleWatch
from pode_fsm.params import FsmParams
from pode_fsm.records import Dock, Move, Recovery
from pode_fsm.recovery import Obstacle, SelfRecovery
from pode_fsm.results import (
    BLOCKED,
    CANCELED,
    DOCK_UNAVAILABLE,
    DOCKED,
    DOCKING,
    HEARTBEAT_LOST,
    IDLE,
    LOCALIZING,
    MOVING,
    NAV_ABORTED,
    NAV_UNAVAILABLE,
    NO_PROGRESS,
    PATH_NOT_CONNECTED,
    RECOVERING,
    TIMEOUT,
    Finish,
)
from pode_fsm.retreat import RETREAT_REASONS, Retreat, RetreatMoves
from pode_fsm.yield_moves import LocalYield
from pode_fsm.yield_nav import NavYield

# ---- core에서도 내보내는 명령, 상태, 결과 이름 ----
__all__ = [
    "BLOCKED",
    "CANCELED",
    "DOCKED",
    "DOCKING",
    "DOCK_UNAVAILABLE",
    "HEARTBEAT_LOST",
    "IDLE",
    "LOCALIZING",
    "MOVING",
    "NAV_ABORTED",
    "NAV_UNAVAILABLE",
    "PATH_NOT_CONNECTED",
    "RECOVERING",
    "TIMEOUT",
    "CancelNav",
    "ClearCostmap",
    "Finish",
    "FsmParams",
    "LimitSpeed",
    "PodeFsm",
    "SendPath",
]


# ---- 믹스인을 묶은 PodeFsm과 내부 상태 초기화 ----
class PodeFsm(NavGoalMoves, RetreatMoves, LocalYield, NavYield, SelfRecovery, ObstacleWatch):
    def __init__(self, params: FsmParams, robot_id: str = ""):
        self.p = params
        self.robot_id = robot_id
        self._priority = NO_PRIORITY
        self._peers: list[Peer] = []
        self._peers_at = -math.inf
        self._active: Move | Dock | Retreat | NavGoal | None = None
        self._goals = NavGoals(params.blocked_after_s, params.nav_progress_m,
                               params.nav_result_grace_s, params.nav_turn_progress_rad,
                               params.nav_turn_window_s, params.unblock_m,
                               params.nav_turn_one_way, params.nav_turn_one_way_step_rad)
        self._rest = IDLE
        self._localized = False
        # Nav2 서버 준비: None은 따지지 않음, 한 번 True가 되면 그대로 둔다
        self._nav_ready: bool | None = None
        self._pose: Sequence[float] | None = None
        self._seq = 0
        self._goal_no = 0  # Move · Retreat goal 차례 번호(SendPath.goal)
        self._nav_running = False
        self._speed_limit: float | None = None
        self._nav_live: dict[int, float] = {}
        self._alive = -math.inf
        self._lost_contact = False
        self._stopped_since: float | None = None
        self._blocked = False
        self._clear_since: float | None = None
        self._blocked_points: list[Point] | None = None
        self._blocked_at: Point | None = None
        self._hold_at: Point | None = None
        self._hold_since: float | None = None
        self._recovery: Recovery | None = None
        self._attempts = 0
        self._attempt_origin: Point | None = None
        self._bseq = 0
        self._backup_running = False
        self._backup_unanswered: dict[int, float] = {}
        # FollowWall static_watch(TT-75): 받은 시각, 장애물 있음과 점, 마지막 끼임 의심 시각
        self._static_at = -math.inf
        self._static_obstacle = False
        self._static_point: Point | None = None
        self._suspect_at = -math.inf
        self._suspect_on = False

    # ---- Nav2 follow_path·navigate_to_pose 서버 준비 ----
    def set_nav_ready(self, ready: bool) -> None:
        if ready:
            self._nav_ready = True
        elif self._nav_ready is not True:
            self._nav_ready = False

    # ---- 상태, 현재 목표, 남은 거리 조회와 하트비트 기록 ----
    def state(self) -> str:
        if not self._localized or self._nav_ready is False:
            return LOCALIZING
        if self._recovery is not None:
            return RECOVERING
        g = self._active
        if (self._blocked or self._hold_at is not None
                or (isinstance(g, NavGoal) and (g.blocked or g.held_at is not None))):
            return BLOCKED
        if isinstance(self._active, (Move, Retreat, NavGoal)):
            return MOVING
        if isinstance(self._active, Dock):
            return DOCKING
        return self._rest

    def current_goal(self) -> str:
        if isinstance(self._active, (Move, NavGoal)):
            return self._active.target_id
        if isinstance(self._active, Dock):
            return self._active.dock_id
        return ""

    def has_goal(self) -> bool:
        return self._active is not None

    def distance_remaining(self, pose: Sequence[float] | None) -> float:
        g = self._active
        if isinstance(g, NavGoal):
            return NavGoals.distance_remaining(g, pose)
        if not isinstance(g, Move):
            return 0.0
        s = self._track(g, pose) if pose is not None else g.s
        return max(0.0, g.route.length - s)

    def is_running(self, goal_id: Hashable) -> bool:
        return self._active is not None and self._active.goal_id == goal_id

    @property
    def recovery_attempts_used(self) -> int:
        return self._attempts

    def heartbeat(self, now: float) -> None:
        self._alive = max(self._alive, now)

    # ---- FollowWall static_watch: 장애물 있음이면 자가 복구 없이 막힘, 진행 없음이면 끝낸다 ----
    def see_static_watch(self, now: float, obstacle: bool, point, suspect: bool,
                         no_progress: bool, moving: bool = False) -> list:
        self._static_at = now
        self._static_obstacle = bool(obstacle)
        self._static_point = (float(point[0]), float(point[1])) if obstacle and point else None
        # 마지막으로 참이었던 때: 참인 동안, 그리고 거짓을 처음 받은 때(그때까지 참이었다)
        flagged = bool(suspect or no_progress)
        if flagged or self._suspect_on:
            self._suspect_at = now
        if not flagged and moving:
            # 감지기(match 방식)가 움직임을 확인하고 의심을 풀었다: 그 뒤 성공은 의심과 상관없다(12-05).
            # goal 끝 reset의 풀림과 12-03 방식은 moving이 거짓이라 지금처럼 suspect_grace_s를 쓴다
            self._suspect_at = -math.inf
        self._suspect_on = flagged
        if no_progress and isinstance(self._active, Move):
            return self._end_active(NO_PROGRESS, stop=True)
        return []

    def _static_seen(self, now: float) -> bool:
        return self._static_obstacle and now - self._static_at <= self.p.static_watch_timeout_s

    def static_point(self, now: float) -> Point | None:
        return self._static_point if self._static_seen(now) else None

    def _with_static(self, obstacle: Obstacle, now: float) -> Obstacle:
        """감지기가 "있음"이면 costmap과 상관없이 앞에 물체가 있다."""
        if not self._static_seen(now):
            return obstacle
        return lambda points: True

    # ---- 경로 이동 요청: 경로 연결 검사 후 Move 시작 ----
    def move(self, goal_id: Hashable, now: float, target_id: str, target: Pose,
             path: Sequence[Point], pose: Sequence[float] | None,
             final_goal: bool = True, mode: str = "", priority: int = NO_PRIORITY,
             free_heading: bool = False) -> list:
        self._alive = max(self._alive, now)
        self._priority = int(priority)
        if self._nav_ready is False:
            return [Finish(goal_id, False, NAV_UNAVAILABLE)]
        if pose is None or mode not in MODES:
            return self._end_active(CANCELED, stop=True) + [Finish(goal_id, False, NAV_ABORTED)]
        if mode == MODE_NAV_GOAL:
            return self._move_nav(goal_id, now, target_id, target, pose)
        here = (float(pose[0]), float(pose[1]))
        tx, ty, tyaw = (float(v) for v in target)
        if path:
            points = [(float(p[0]), float(p[1])) for p in path]
            _, off = Polyline(points).project(here)
            if off > self.p.connect_tolerance_m:
                return (self._end_active(CANCELED, stop=True)
                        + [Finish(goal_id, False, PATH_NOT_CONNECTED)])
            if math.dist(points[-1], (tx, ty)) > 1e-6:
                points.append((tx, ty))
        else:
            points = [here, (tx, ty)]
        handover = self._goals.busy(now)
        cmds = self._end_active(CANCELED, stop=handover)
        g = Move(goal_id, target_id, (tx, ty, tyaw), Polyline(points), final_goal=final_goal,
                  free_heading=free_heading, no=self._next_goal_no())
        g.s, _ = g.route.project(here)
        g.s_start = g.s
        self._active = g
        self._stopped_since = None
        if handover:
            g.handover_since = now
            return cmds
        return cmds + self._send_rest(g, now, pose)

    # ---- 도킹과 취소 요청 처리 ----
    def dock(self, goal_id: Hashable, now: float, dock_id: str) -> list:
        self._alive = max(self._alive, now)
        cmds = self._end_active(CANCELED, stop=True)
        return cmds + [Finish(goal_id, False, DOCK_UNAVAILABLE)]

    # ---- 동작 없음 도킹: DOCKING으로 두었다가 dock_done에서 성공 ----
    # TODO(no-motion): pode_dock이 오면 지운다
    def dock_wait(self, goal_id: Hashable, now: float, dock_id: str) -> list:
        self._alive = max(self._alive, now)
        cmds = self._end_active(CANCELED, stop=True)
        self._active = Dock(goal_id, dock_id)
        return cmds

    def dock_done(self, goal_id: Hashable) -> list:
        if not (isinstance(self._active, Dock) and self._active.goal_id == goal_id):
            return []
        self._active = None
        self._rest = DOCKED
        return [Finish(goal_id, True, "")]

    def cancel(self, goal_id: Hashable, now: float) -> list:
        if not self.is_running(goal_id):
            return []
        return self._end_active(CANCELED, stop=True)

    # ---- 물러나기 결과 사유: 서버가 없어 못 보냈으면 NAV_UNAVAILABLE ----
    @staticmethod
    def _retreat_reason(outcome: str, error_code: int) -> str:
        return NAV_UNAVAILABLE if outcome == "unavailable" else reason_of(outcome, error_code)

    # ---- FollowPath 결과 처리: 도착, 재전송, 복구, 대기, 실패 ----
    def nav_result(self, seq: int, outcome: str, now: float, pose: Sequence[float] | None,
                   obstacle: Obstacle, error_code: int = 0) -> list:
        self._nav_live.pop(seq, None)
        obstacle = self._with_static(obstacle, now)
        g = self._active
        if isinstance(g, Retreat):
            if g.route is None or g.seq == 0 or seq != g.seq:
                return []
            self._active = None
            self._rest = IDLE
            return ([Finish(g.goal_id, outcome == "succeeded", self._retreat_reason(outcome,
                                                                                     error_code))]
                    + self._end_active("", stop=True))
        if not isinstance(g, Move) or seq != g.seq:
            return []
        g.nav_running = False
        if self._recovery is not None and (self._recovery.backup_seq is not None
                                           or self._recovery.wait_until is not None):
            return []
        if outcome == "rejected":
            return self._end_active(NAV_ABORTED, stop=True)
        if outcome == "unavailable":
            return self._end_active(NAV_UNAVAILABLE, stop=True)
        if outcome == "succeeded":
            if now - self._suspect_at <= self.p.suspect_grace_s:
                # 끼임 의심 중 추정 자세가 목표에 닿은 성공은 믿지 않는다
                return self._end_active(NO_PROGRESS, stop=True)
            if pose is not None and math.dist(pose[:2], g.target[:2]) <= self.p.arrival_tolerance_m:
                if self.p.static_watch:
                    # 의심 메시지는 다른 토픽이라 결과보다 늦게 닿을 수 있다: tick에서 마저 본다
                    g.succeeded_at = now
                    return []
                return self._succeed(g)
            g.far_successes += 1
            if g.far_successes > self.p.far_success_limit:
                return self._end_active(NAV_ABORTED, stop=True)
            return self._send_rest(g, now, pose)
        if (outcome == "aborted" and not self._blocked and not self._static_seen(now)
                and self._can_recover(pose)):
            return self._start_attempt(g, now, pose)
        self._recovery = None
        if pose is not None and obstacle(self._ahead(g, pose)):
            g.waiting_since = now
            if g.blocked_since is None:
                g.blocked_since = now
            return []
        return self._end_active(NAV_ABORTED, stop=True)

    def _succeed(self, g: Move) -> list:
        self._active = None
        self._rest = IDLE
        self._attempts, self._attempt_origin = 0, None
        return [Finish(g.goal_id, True, "")] + self._end_active("", stop=True)

    def _held_success(self, g: Move, now: float) -> list:
        """미뤄 둔 성공: success_hold_s가 지나면, 결과 앞 suspect_grace_s 창부터 지금까지
        의심이 있었으면 NO_PROGRESS, 없었으면 성공으로 끝낸다."""
        if now - g.succeeded_at < self.p.success_hold_s:
            return []
        if self._suspect_at >= g.succeeded_at - self.p.suspect_grace_s:
            return self._end_active(NO_PROGRESS, stop=True)
        return self._succeed(g)

    # ---- (가) 수락 뒤 피드백 · 결과가 없는 FollowPath: 취소 없이 다시 보내거나 실패 ----
    # 묵은 seq는 결과가 올 때까지 바쁨으로 둔다(새 goal이 밀어내면 결과가 온다)
    def follow_stale(self, seq: int, now: float, pose: Sequence[float] | None,
                     obstacle: Obstacle) -> list:
        g = self._active
        if self.p.follow_watch_s <= 0 or seq == 0:
            return []
        if isinstance(g, Retreat):
            # 처음 시간 한도가 지났으면 다시 보내지 않고 시간 초과에 맡긴다
            if g.route is None or seq != g.seq or now - g.since >= g.allowance_s:
                return []
        elif not isinstance(g, Move) or seq != g.seq or not g.nav_running:
            return []
        if g.resends >= self.p.follow_resend_max:
            return self.nav_lost(seq, now, pose, obstacle)
        g.resends += 1
        if isinstance(g, Retreat):
            # 다시 보내도 물러나기 시간 한도는 늘리지 않는다
            since, allowance = g.since, g.allowance_s
            cmds = self._start_reverse_path(g, now, pose)
            g.since, g.allowance_s = since, allowance
            return cmds
        return self._send_rest(g, now, pose)

    # ---- 후진(BackUp) 결과 처리 ----
    def backup_result(self, seq: int, outcome: str, now: float,
                      pose: Sequence[float] | None, error_code: int = 0) -> list:
        self._backup_unanswered.pop(seq, None)
        r, g = self._recovery, self._active
        if isinstance(g, Retreat):
            if g.route is not None or g.seq != seq:
                return []
            self._backup_running = False
            self._active = None
            self._rest = IDLE
            return [Finish(g.goal_id, outcome == "succeeded",
                           self._retreat_reason(outcome, error_code))]
        if r is not None and r.local and r.backup_seq == seq and isinstance(g, NavGoal):
            return self._nav_backup_result(g, now, pose)
        if r is None or r.backup_seq != seq or not isinstance(g, Move):
            return []
        self._backup_running = False
        return self._follow_again(g, r, now, pose)

    # ---- 주기 처리(tick) ----
    def tick(self, now: float, pose: Sequence[float] | None, speed: tuple[float, float],
             obstacle: Obstacle) -> list:
        # ---- 위치 갱신과 하트비트 끊김, 위치 상실 처리 ----
        self._localized = pose is not None
        self._lost_contact = False
        obstacle = self._with_static(obstacle, now)
        if pose is not None:
            self._pose = pose
        cmds: list = []
        g = self._active
        if g is not None and self._heartbeat_lost(now) and self._stops_on_heartbeat_loss():
            self._lost_contact = True
            cmds += self._end_active(HEARTBEAT_LOST, stop=True)
            g = None
        if g is not None and pose is None:
            cmds += self._end_active(NAV_ABORTED, stop=True)
            g = None
        if isinstance(g, Move) and g.succeeded_at is not None:
            # Nav2는 끝났다: 하트비트 끊김 · 위치 상실을 본 뒤 미뤄 둔 성공만 마저 본다
            return cmds + self._held_success(g, now) + self._limit_speed()
        if isinstance(g, Move) and pose is not None:
            g.s = self._track(g, pose)
        # ---- goal 넘겨받기와 NavGoal 감시, 로봇단 교착 처리 ----
        if self._handing_over(g):
            cmds += self._hand_over(now, g, pose, speed)
            if self._handing_over(self._active):
                return cmds + self._limit_speed()
            g = self._active
        if isinstance(g, NavGoal):
            self._goals.watch(g, now, pose)
            if self.p.local_yield:
                cmds += self._watch_nav_yield(now, g, pose, speed)
        # ---- 물러나기 시작과 시간 초과 확인 ----
        if isinstance(g, Retreat) and g.seq == 0:
            if self._motion_ended(now, speed):
                cmds += self._start_retreat(g, now, pose)
            elif now - g.since >= g.allowance_s:
                cmds += self._end_active(TIMEOUT, stop=True)
                g = None
        elif (isinstance(g, Retreat)
                and now - g.since >= g.allowance_s + self.p.backup_result_grace_s):
            cmds += self._end_active(TIMEOUT, stop=True)
            g = None
        # ---- 복구, 장애물, 막힘 시간 초과 감시와 남은 경로 재전송 ----
        cmds += self._watch_recovery(now, g, pose, obstacle)
        g = self._active
        cmds += self._watch_obstacle(now, g, pose, speed, obstacle)
        g = self._active
        if (isinstance(g, Move) and g.blocked_since is not None
                and now - g.blocked_since >= self.p.block_timeout_s):
            cmds += self._end_active(TIMEOUT, stop=True)
            g = None
        if (isinstance(g, Move) and g.nav_running and pose is not None
                and g.route.length - g.s < self.p.refresh_within_m
                and now - g.last_send >= self.p.refresh_every_s):
            cmds += self._send_rest(g, now, pose)
        return cmds + self._limit_speed()

    # ---- 하트비트 끊김 판정과 속도 제한 명령 만들기 ----
    def _heartbeat_lost(self, now: float) -> bool:
        return self.p.heartbeat_timeout_s > 0 and now - self._alive >= self.p.heartbeat_timeout_s

    def _stops_on_heartbeat_loss(self) -> bool:
        return True

    def _limit_speed(self) -> list:
        g = self._active
        limit = 0.0
        if (isinstance(g, Retreat) and g.route is not None
                and g.speed_mps < self.p.reverse_speed_mps):
            limit = g.speed_mps
        if isinstance(g, Move) and not g.final_goal:
            left = max(0.0, g.route.length - g.s)
            left = max(0.0, left - self.p.horizon_cap_mps * self.p.horizon_latency_s)
            v = max(self.p.horizon_min_mps, math.sqrt(2.0 * self.p.horizon_decel_mps2 * left))
            limit = math.floor(v * 100.0) / 100.0 if v < self.p.horizon_cap_mps else 0.0
        if limit == self._speed_limit:
            return []
        self._speed_limit = limit
        return [LimitSpeed(limit)]

    # ---- 남은 경로를 이어 SendPath 보내기 ----
    def _send_rest(self, g: Move, now: float, pose: Sequence[float] | None = None) -> list:
        if pose is not None:
            g.s = self._track(g, pose)
        self._seq += 1
        g.seq = self._seq
        g.nav_running = True
        g.last_send = now
        self._nav_running = True
        self._nav_live[g.seq] = math.inf
        rest, g.sent_from, g.sent_lead = joined_rest(
            g.route, g.s, self.p.turn_radius_m, pose, self.p.join_min_off_m, self.p.join_slope)
        g.sent = Polyline(rest)
        poses = poses_along(rest, g.target[2], self.p.path_step_m)
        return [SendPath(g.seq, poses, final_goal=g.final_goal, free_heading=g.free_heading,
                         goal=g.no)]

    def _next_goal_no(self) -> int:
        self._goal_no += 1
        return self._goal_no

    # ---- 현재 goal 종료와 주행, 후진 취소 ----
    def _end_active(self, reason: str, stop: bool) -> list:
        g = self._active
        cmds: list = []
        if g is not None:
            if isinstance(g, Move) and self._blocked and self._pose is not None:
                self._blocked_points = self._ahead(g, self._pose)
            self._active = None
            self._rest = IDLE
            if isinstance(g, Retreat) and reason not in RETREAT_REASONS:
                reason = FAILED
            cmds.append(Finish(g.goal_id, False, reason))
        if stop and self._nav_running:
            self._nav_running = False
            cmds.append(CancelNav())
        if stop:
            cmds += self._goals.stop()
        self._recovery = None
        if self._backup_running:
            self._backup_running = False
            cmds.append(CancelBackUp())
        return cmds


# static_watch의 의심 · 진행 없음은 지금 FollowPath goal을 보낸 뒤 이만큼 지나 찍힌 것만 믿는다.
# FollowWall은 끝이 다른 새 goal에서 진행 없음 걸어 둠을 풀고, 걸어 둔 동안은 같은 값을 되풀이해 낸다.
# 그래서 앞 goal의 늦은 메시지를 지금 goal에 붙이지 않고, 정말 걸어 두었으면 다음 메시지로 다시 받는다
STATIC_FLAGS_FRESH_S = 0.2


def static_flags_fresh(stamp_ns: int, sent_ns: int | None) -> bool:
    """stamp_ns: static_watch 메시지 시각, sent_ns: 지금 FollowPath goal을 보낸 시각(같은 ROS 시계)."""
    return sent_ns is None or stamp_ns >= sent_ns + int(STATIC_FLAGS_FRESH_S * 1e9)


class StaticFlagGate:
    """거르기 시각은 새 Move · Retreat goal의 첫 SendPath에서만 잡는다(12-05 검토).
    같은 goal을 다시 보낼 때(follow_stale, 먼 성공 뒤 _send_rest) 시각을 새로 잡으면,
    다시 보내기 직전에 찍힌 진짜 의심이 늦게 닿았을 때 버려진다."""

    def __init__(self):
        self.sent_ns: int | None = None
        self._goal: int | None = None

    def sent(self, goal: int, now_ns: int) -> None:
        if goal != self._goal:
            self._goal = goal
            self.sent_ns = now_ns

    def fresh(self, stamp_ns: int) -> bool:
        return static_flags_fresh(stamp_ns, self.sent_ns)
