# ---- 길 찾기 실패 뒤 물러나기(plan_fail_backup_m, 기본 끔) ----
# 운반 로봇이 길을 찾아 달리는 다리(NAV_GOAL)를 NAV_ABORTED로 끝내면, 룰이 실패를 센 뒤 다시 보내기 전에 이만큼 곧게
# 물러난다. 다 물러나면 같은 길을 바로 다시 보낸다. 못 물러나면(뒤가 막힘 · 쥔 구역 밖) 룰이 하던 대로 기다렸다 보낸다.
# 다시 보내기 전에 보고 자세가 지도와 맞는지 본다(agent_place.py, agent_pose_fit 0이면 안 본다). 틀렸으면 고친다.
# 고칠 수 없거나, 물러난 뒤의 둘레를 모르면 그 길을 보내지 않고 실패 하나로 센 뒤(POSE_LOST) 한 번 더 물러난다.
# 시도 수와 격리 한도(move_retry_limit)는 그대로라, 끝내 못 고치면 POSE_LOST로 격리된다.
# 물러나기 시작부터 다시 보낼 때까지는 관제의 다른 주행 · 룰 복구가 손대지 않는다(_agent_holds, _agent_quiet).
# 길 없이 거리만 보내므로 로봇의 Nav2 BackUp이 뒤를 보며 간다.
from __future__ import annotations

from dataclasses import dataclass

from fleet_core.agent_recovery.view import back_point, inside_held
from fleet_core.common.commands import RetreatCmd
from fleet_core.fleet_map import NAV_GOAL, RETREAT
from fleet_core.traffic.mission import NAV_ABORTED, POSE_LOST

from .agent_place import MAP_WAIT_S, PLACING, RESEND, PoseCheck
from .robots import Goal

PLAN_BACKUP = "plan_backup"  # 이 후진 goal의 종류(관제의 다른 결과 처리가 손대지 않는다)
BACKING = "backing"
NOT_STARTED = ("REJECTED", "NOT_SENT")  # 로봇이 움직이지 않은 끝
# 결과를 몰라도 로봇은 늦어도 이때 선다(retreat.py): 앞 주행이 서기를 retreat_stop_wait_s(3 s)까지 기다린 뒤 거리/속도의 두 배 + 2 s.
# 1 s는 명령이 닿는 시간
LOST_EXTRA_S = 6.0


@dataclass
class Hold:
    """물러나기 시작부터 원래 길을 다시 보낼 때까지. 위치 확인(agent_place)이 Episode에서 쓰는 칸을 같은 이름으로 둔다."""
    at: tuple
    done_at: int
    phase: str = BACKING
    check: PoseCheck | None = None
    lost: bool = False
    moved: bool = False
    fixes: int = 0
    still_at: float = 0.0  # 결과를 몰라도 이때부터는 서 있다(로봇의 후진 시한)
    before: bool = False  # 지금 물러나기를 보내기 전의 moved


class PlanBackup:
    def _plan_holds(self) -> dict:
        return self.__dict__.setdefault("_plan_held", {})

    def _back_up_after_plan_fail(self, m, reason: str, mode: str) -> None:
        if (not self.params.plan_fail_backup_m or reason != NAV_ABORTED or mode != NAV_GOAL
                or m.name in self._cleaners):
            return
        if m.goal is not None or m.health.fault or self._agent_holds(m):
            return  # 격리됐거나 에이전트가 맡았다
        now = self._clock()
        if m.health.comm or now - m.report.last_seen > self.params.comm_timeout_s:
            return  # 소식이 끊겨 지금 자리를 모른다(health.comm은 틱에서만 바뀐다)
        if self._agent_barred(m):
            return  # 관제가 새 goal을 내지 않는 동안에는 움직이지 않는다(drive.step과 같다)
        hold = Hold((m.x, m.y, m.yaw), m.route.done if m.route is not None else 0)
        self._plan_holds()[m.name] = hold
        self._plan_back(m, hold, now)

    def _plan_back(self, m, hold: Hold, now: float) -> None:
        d, here = self.params.plan_fail_backup_m, (m.x, m.y)
        if not inside_held(self.site, tuple(self.grants.held_by(m.name)), here, back_point((*here, m.yaw), d)):
            self._event("INFO", "PLAN_BACKUP_FAILED", f"{d:.2f} m back leaves its zones", m.name)
            self._plan_look(m, hold, now)
            return
        goal_id, route = self._next_goal_id(), m.route
        hold.phase, hold.before, hold.moved = BACKING, hold.moved, True
        hold.still_at = now + d / self.params.retreat_speed_mps * 2.0 + LOST_EXTRA_S
        self._out.append(RetreatCmd(m.name, goal_id, d, self.params.retreat_speed_mps, ()))
        self._set_goal(m, Goal(PLAN_BACKUP, goal_id, route.done if route is not None else 0, m.node, RETREAT))
        self._event("INFO", "PLAN_BACKUP", f"backs {d:.2f} m from ({m.x:.3f}, {m.y:.3f})", m.name)

    def _plan_backup_ended(self, robot, goal_id, success: bool, reason: str,
                           lost: bool = False) -> bool:
        """이 물러나기의 끝이면 참. 못 물러났으면 룰이 하던 대로 move_retry_wait_s를 기다린다."""
        m = self._robots.get(robot)
        if m is None or m.goal is None or m.goal.kind != PLAN_BACKUP or m.goal.id != goal_id:
            return False
        now, hold = self._clock(), self._plan_holds().get(robot)
        if lost:
            self._cancel_goal(m)  # 결과를 모른다: 취소가 닿지 않으면 로봇이 아직 물러나고 있을 수 있다
        else:
            self._clear_goal(m)
        if success:
            self._event("INFO", "PLAN_BACKUP_DONE", f"stands at ({m.x:.3f}, {m.y:.3f})", m.name)
        else:
            self._event("INFO", "PLAN_BACKUP_FAILED", reason or "FAILED", m.name)
        if hold is None:
            m.retry_at = now + self.params.move_retry_wait_s
            return True
        if not lost:
            hold.still_at = now
        m.retry_at = now if success else hold.still_at + self.params.move_retry_wait_s
        if reason in NOT_STARTED:
            hold.moved = hold.before
        self._plan_look(m, hold, now)
        return True

    def _plan_look(self, m, hold: Hold, now: float) -> None:
        """로봇이 선 뒤에 만든 지도로 위치를 본다."""
        since = max(now, hold.still_at)
        self._agent_place(m, hold, now, RESEND, since=since, wait_s=since - now + MAP_WAIT_S)

    # ---- 틱마다: 위치 확인을 이어 가고, 물러나기가 다른 까닭으로 거둬졌으면 거기서 확인한다 ----
    def _plan_backup_tick(self, now: float) -> None:
        for name, hold in list(self._plan_holds().items()):
            m = self._robots.get(name)
            if m is None or m.health.fault or not m.live:
                self._plan_release(name, hold)
                if m is not None and m.health.fault and self._plan_unsure(hold):
                    m.health.pose_doubt = True  # 다른 까닭으로 섰다: 풀 때 위치를 보게 한다
            elif m.health.comm:
                if m.goal is None:  # 소식이 돌아온 뒤의 자세와 지도로 처음부터 본다
                    since = max(now, hold.still_at)
                    hold.phase, hold.check = PLACING, PoseCheck(RESEND, "", since, since + MAP_WAIT_S)
            elif hold.phase == PLACING:
                self._agent_placing(m, hold, now)
            elif m.goal is None:  # STOP이 물러나기를 거뒀다. 취소가 아직 닿지 않았을 수 있다
                m.retry_at = max(m.retry_at, hold.still_at)
                self._plan_look(m, hold, now)
            elif now >= hold.still_at:  # 결과가 끝내 오지 않는다
                self._plan_backup_ended(name, m.goal.id, False, "LOST", lost=True)

    def _plan_unsure(self, hold: Hold) -> bool:
        return self.params.agent_pose_fit > 0.0 and (hold.lost or hold.moved)

    def _plan_release(self, name: str, hold: Hold) -> None:
        self._plan_holds().pop(name, None)
        if hold.check is not None and hold.check.job is not None:
            hold.check.job.cancel()

    def _plan_backup_placed(self, m, hold: Hold, now: float, trouble: str) -> None:
        """위치 확인이 끝났다. trouble이 비면 맞거나 고쳤다."""
        if not trouble and hold.fixes:
            trouble = self._agent_stand_in_a_held_zone(m, hold) or self._agent_faces_away(m, now)
        elif trouble and not self._plan_unsure(hold):
            trouble = ""  # 둘레는 모르지만 움직이지 않았다: 룰이 하던 대로
        if not trouble:
            self._plan_release(m.name, hold)
            return
        self._event("WARN", "PLAN_BACKUP_UNSURE", trouble, m.name)
        self._count_failure(m, POSE_LOST)
        if not m.health.fault and self._agent_barred(m):
            self._agent_isolate(m, trouble)  # 지금은 더 해 볼 수 없다. 풀리면 틀린 자세로 그 길을 보내게 된다
        if m.health.fault:
            self._plan_release(m.name, hold)
            return
        self._plan_back(m, hold, now)
