# ---- 길 찾기 실패 뒤 물러나기(plan_fail_backup_m, 기본 끔) ----
# 운반 로봇이 길을 찾아 달리는 다리(NAV_GOAL)를 NAV_ABORTED로 끝내면, 룰이 실패를 센 뒤 다시 보내기 전에 이만큼 곧게
# 물러난다. 다 물러나면 같은 길을 바로 다시 보낸다. 못 물러나면(뒤가 막힘 · 쥔 구역 밖) 룰이 하던 대로 기다렸다 보낸다.
# 시도 수와 격리 한도(move_retry_limit)는 그대로다. 길 없이 거리만 보내므로 로봇의 Nav2 BackUp이 뒤를 보며 간다.
from __future__ import annotations

from fleet_core.agent_recovery.view import back_point, inside_held
from fleet_core.common.commands import RetreatCmd
from fleet_core.fleet_map import NAV_GOAL, RETREAT
from fleet_core.traffic.mission import NAV_ABORTED

from .robots import Goal

PLAN_BACKUP = "plan_backup"  # 이 후진 goal의 종류(관제의 다른 결과 처리가 손대지 않는다)


class PlanBackup:
    def _back_up_after_plan_fail(self, m, reason: str, mode: str) -> None:
        d = self.params.plan_fail_backup_m
        if not d or reason != NAV_ABORTED or mode != NAV_GOAL or m.name in self._cleaners:
            return
        if m.goal is not None or m.health.fault or m.health.comm or self._agent_holds(m):
            return  # 격리됐거나, 소식이 끊겨 지금 자리를 모르거나, 에이전트가 맡았다
        if not self.running or m.mode_wait or m.manual_hold:
            return  # 관제가 새 goal을 내지 않는 동안에는 움직이지 않는다(drive.step과 같다)
        here = (m.x, m.y)
        if not inside_held(self.site, tuple(self.grants.held_by(m.name)), here,
                           back_point((*here, m.yaw), d)):
            self._event("INFO", "PLAN_BACKUP_FAILED", f"{d:.2f} m back leaves its zones", m.name)
            return
        goal_id, route = self._next_goal_id(), m.route
        self._out.append(RetreatCmd(m.name, goal_id, d, self.params.retreat_speed_mps, ()))
        self._set_goal(m, Goal(PLAN_BACKUP, goal_id, route.done if route is not None else 0,
                               m.node, RETREAT))
        self._event("INFO", "PLAN_BACKUP", f"backs {d:.2f} m from ({m.x:.3f}, {m.y:.3f})", m.name)

    def _plan_backup_ended(self, robot, goal_id, success: bool, reason: str,
                           lost: bool = False) -> bool:
        """이 물러나기의 끝이면 참. 못 물러났으면 룰이 하던 대로 move_retry_wait_s를 기다린다."""
        m = self._robots.get(robot)
        if m is None or m.goal is None or m.goal.kind != PLAN_BACKUP or m.goal.id != goal_id:
            return False
        p, now = self.params, self._clock()
        if lost:
            self._cancel_goal(m)  # 결과를 모른다: 로봇이 아직 물러나고 있을 수 있다
        else:
            self._clear_goal(m)
        m.retry_at = now + p.move_retry_wait_s
        if lost:  # 취소가 닿지 않아도 로봇의 후진이 제 시한(retreat.py: 거리/속도의 두 배 + 2 s)에 끝난 뒤에 보낸다
            m.retry_at += p.plan_fail_backup_m / p.retreat_speed_mps * 2.0 + 2.0
        if success:
            m.retry_at = now
            self._event("INFO", "PLAN_BACKUP_DONE", f"stands at ({m.x:.3f}, {m.y:.3f}), sends the "
                        "same way again", m.name)
        else:
            self._event("INFO", "PLAN_BACKUP_FAILED", reason or "FAILED", m.name)
        return True
