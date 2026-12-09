# ---- 주행 중 장애물로 막힘을 감시하는 믹스인 ----
from __future__ import annotations

import math
from collections.abc import Sequence

from pode_fsm.commands import CancelNav
from pode_fsm.geometry import Point, Pose, rounded_at
from pode_fsm.loc_trust import Log
from pode_fsm.records import Move
from pode_fsm.recovery import Obstacle


# ---- 정지와 장애물로 막힘 판정과 해제 ----
class ObstacleWatch:
    def _watch_obstacle(self, now, g, pose, speed, obstacle: Obstacle) -> list:
        r = self._recovery
        if r is not None and (r.backup_seq is not None or r.wait_until is not None):
            self._stopped_since = None
            return []
        # ---- 정지 시작 시각 기록 ----
        lin, ang = speed
        stopped = abs(lin) < self.p.stopped_speed_mps and abs(ang) < self.p.stopped_turn_rps
        moving_goal = isinstance(g, Move)
        if moving_goal and stopped:
            if self._stopped_since is None:
                self._stopped_since = now
        else:
            self._stopped_since = None
        if pose is None:
            return []
        if self._hold_at is not None:
            self._watch_hold(now, g, pose, obstacle)
        # ---- 청소 줄: 달리는 중에도 앞길이 막히면 선다(odom 속도와 상관없이) ----
        if moving_goal and self._ahead_stop_on(g):
            hit = self._ahead_hit(g, pose, obstacle)
            if hit is not None:
                cmds = self._stop_ahead(g, now, pose, hit)
                if not g.target_id.startswith(self.p.ahead_stop_prefix):  # 넓힌 쪽(ahead_all_legs)으로 섬
                    cmds = [Log("info", f"AHEAD_STOP leg={g.target_id} "
                                        f"hit=({hit[0]:.3f},{hit[1]:.3f})"), *cmds]
                return cmds
        if not moving_goal and not (self._blocked and self._blocked_points):
            self._blocked, self._clear_since = False, None
            return []
        waiting = moving_goal and g.waiting_since is not None
        stood = self._stopped_since is not None and now - self._stopped_since >= \
            self.p.block_report_s
        if not (self._blocked or waiting or stood):
            return []
        # ---- 장애물이 보이면 복구 시도 또는 막힘 표시 ----
        if not moving_goal:
            points = self._blocked_points
        else:  # 앞길 정지로 섰으면 그 거리만 본다(더 먼 물체는 다시 달리다 또 선다)
            points = self._ahead(g, pose, self.p.ahead_stop_m if g.ahead_stopped else None)
        if moving_goal and g.ahead_stopped and self._by_body(obstacle):
            seen = self._ahead_hit(g, pose, obstacle) is not None  # 선 방식 그대로 풀림을 본다
        else:
            seen = obstacle(points)
        if seen:
            self._clear_since = None
            if stood and moving_goal and not self._blocked and self._can_recover(pose):
                return self._start_attempt(g, now, pose)
            if stood:
                self._recovery = None
                self._mark_blocked(pose)
            if moving_goal and self._blocked and g.blocked_since is None:
                g.blocked_since = now
            return []
        # ---- 장애물이 사라진 채 유지되면 막힘 해제와 기다리던 경로 다시 보내기 ----
        if self._clear_since is None:
            self._clear_since = now
        if now - self._clear_since < self.p.block_clear_s:
            return []
        if self._blocked:
            # 보고만 BLOCKED로 남긴다(판단에는 쓰지 않음)
            self._hold_at, self._hold_since = self._blocked_at, self._clear_since
        self._blocked, self._clear_since, self._blocked_points = False, None, None
        self._ahead_point = None
        if moving_goal:
            g.blocked_since = None
            g.ahead_stopped = False
        if waiting:
            g.waiting_since = None
            return self._send_rest(g, now, pose)
        return []

    # ---- 앞길 정지(ahead_stop): 청소 줄을 달리는 중 경로 위 가까운 점이 막힘 ----
    def _ahead_stop_on(self, g: Move) -> bool:
        # 앞 goal의 막힘 보고가 남아 있어도 이 goal의 길은 본다.
        # 접두어 규칙은 그대로 두고, ahead_all_legs는 빼는 목록에 없는 다리로 넓힌다(몸 모양 검사와 함께만)
        named = g.target_id.startswith(self.p.ahead_stop_prefix)
        wide = (self.p.ahead_all_legs and self.p.ahead_footprint
                and g.target_id not in self.p.guard_skip_ids.split())
        return (self.p.ahead_stop and g.nav_running and g.waiting_since is None
                and not g.ahead_stopped and self._recovery is None and (named or wide))

    def _by_body(self, obstacle: Obstacle) -> bool:
        return self.p.ahead_stop and self.p.ahead_footprint and hasattr(obstacle, "lethal_in")

    def _ahead_hit(self, g: Move, pose: Sequence[float], obstacle: Obstacle) -> Point | None:
        if self._by_body(obstacle):
            # 표본 자세마다 넓힌 발자국 안의 LETHAL 칸, 알리는 점은 걸린 표본의 로봇 중심에 가장 가까운 그 칸
            poses = self._ahead_poses(g, pose, self.p.ahead_stop_m)
            hit = obstacle.lethal_in([self._body_at(q) for q in poses], self.p.ahead_margin_m,
                                     [(float(q[0]), float(q[1])) for q in poses])
            return None if hit is None else (float(hit[1][0]), float(hit[1][1]))
        for p in self._ahead(g, pose, self.p.ahead_stop_m):
            if obstacle([p]):
                return (float(p[0]), float(p[1]))
        return None

    def _stop_ahead(self, g: Move, now: float, pose: Sequence[float], hit: Point) -> list:
        g.waiting_since = now
        if g.blocked_since is None:
            g.blocked_since = now
        g.ahead_stopped = True
        self._mark_blocked(pose)
        # 새 정지: 앞 goal에서 남은 풀림 시계와 막힌 자리를 이 자리로 바꾼다
        self._clear_since = None
        self._blocked_at = (float(pose[0]), float(pose[1]))
        self._ahead_point = hit
        if not self._nav_running:
            return []
        self._nav_running = g.nav_running = False
        return [CancelNav()]

    # ---- 막힘 표시와 보고용 막힘 유지(hold) ----
    def _mark_blocked(self, pose) -> None:
        if not self._blocked and pose is not None:
            self._blocked_at = (float(pose[0]), float(pose[1]))
        self._blocked = True
        self._drop_hold()

    def _drop_hold(self) -> None:
        self._hold_at = self._hold_since = None

    def _watch_hold(self, now, g, pose, obstacle) -> None:
        # 막힌 자리에서 unblock_m 벗어나면 해제(보고만, 정지 시각은 건드리지 않음)
        if math.dist(pose[:2], self._hold_at) >= self.p.unblock_m:
            self._drop_hold()
            return
        # 경로를 달릴 때만 물체를 본다. 목표가 없으면 시간으로만 끝낸다
        if isinstance(g, Move) and obstacle(self._ahead(g, pose)):
            self._hold_since = None
            return
        if self._hold_since is None:
            self._hold_since = now
        if now - self._hold_since >= self.p.unblock_clear_s:
            self._drop_hold()

    # ---- 경로 위 현재 위치와 앞쪽 검사 점 계산 ----
    def _track(self, g: Move, pose: Sequence[float]) -> float:
        s, _ = g.route.project(pose[:2], s_min=g.s - self.p.track_back_m,
                               s_max=g.s + self.p.track_ahead_m)
        return s

    def _ahead(self, g: Move, pose: Sequence[float], length: float | None = None) -> list[Point]:
        """경로를 따라 앞 length(기본 block_lookahead_m)까지, 양 끝을 넣어 block_sample_m 이하 간격의 점."""
        line, s = self._ahead_from(g, pose)
        length = self.p.block_lookahead_m if length is None else length
        return line.sample(s, s + length, self.p.block_sample_m)

    def _ahead_poses(self, g: Move, pose: Sequence[float], length: float) -> list[Pose]:
        """_ahead와 같은 점에 그 자리 경로 방향을 붙인 자세."""
        line, s = self._ahead_from(g, pose)
        s1 = min(s + length, line.length)
        s0 = min(max(s, 0.0), s1)
        n = max(1, math.ceil((s1 - s0) / self.p.block_sample_m - 1e-9))
        out = []
        for i in range(n + 1):
            d = s0 + (s1 - s0) * i / n
            x, y = line.point_at(d)
            out.append((x, y, line.heading_at(d)))
        return out

    def _body_at(self, pose: Pose) -> list[Point]:
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return [(x + c * fx - s * fy, y + s * fx + c * fy) for fx, fy in self.p.footprint]

    def _ahead_from(self, g: Move, pose: Sequence[float]):
        """앞길을 볼 선(보낸 경로, 없으면 전체 경로)과 그 위 현재 거리."""
        line = g.sent
        if line is None:
            return g.route, self._track(g, pose)
        gone = rounded_at(g.route, self._track(g, pose), self.p.turn_radius_m) - g.sent_from
        at = min(g.sent_lead + max(gone, 0.0), line.length)
        low = 0.0 if gone < 0.0 else at - self.p.track_back_m
        s, _ = line.project(pose[:2], s_min=low, s_max=at + self.p.track_back_m)
        return line, s
