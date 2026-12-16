# ---- Nav2 goal 주행 중 길 만들기 실패 재시도 믹스인(plan_fail_retry) ----
from __future__ import annotations

from collections.abc import Sequence

from pode_fsm.backup import CancelBackUp
from pode_fsm.nav_goal import NavGoal
from pode_fsm.plan_retry import BACK_UP, GIVE_UP, WAIT
from pode_fsm.records import Recovery
from pode_fsm.results import NAV_ABORTED
from pode_fsm.yield_nav import PENDING


class PlanRetryMoves:
    # ---- planner 결과 하나: 이어서 실패하면 멈추고 물러나거나 기다린다 ----
    def plan_result(self, ok: bool, now: float, pose: Sequence[float] | None,
                    own_blocked: bool) -> list:
        t, g, r = self._plan_retry, self._active, self._recovery
        if t is None or pose is None or not isinstance(g, NavGoal) or g.seq == 0:
            return []
        if r is not None and r.backup_seq is not None:
            return []  # 멈추거나 기다리거나 물러나는 중에 온 옛 결과
        if ok:
            t.ok()
            if r is not None and r.plan:
                self._recovery = None
            return []
        if g.plan_spent or not t.failed(pose):
            return []
        was_spent = t.spent
        step = t.next(own_blocked)
        if step == GIVE_UP:
            if was_spent:
                return self._end_active(NAV_ABORTED, stop=True)
            # goal은 그대로 둔다: 장애물이 없어지면 Nav2가 다시 짜서 간다
            self._recovery = None
            g.plan_spent = True
            self._goals.mark_blocked(g, (float(pose[0]), float(pose[1])))
            return []
        if r is not None and not r.plan and r.wait_until is not None:
            self._refund_attempt()  # 교착 처리가 막 기다리던 참이면 그 시도는 쓰지 않은 것
        self._recovery = Recovery(
            stuck_s=0.0, local=True, plan=True, stood_since=now,
            backup_seq=PENDING, backup_since=now,
            backup_m=self.p.plan_fail_backup_m if step == BACK_UP else 0.0,
            wait_until=now + self.p.plan_fail_wait_s if step == WAIT else None)
        return self._goals.stop()

    # ---- 기다림이 끝나거나 후진이 끝나면 같은 goal을 다시 보낸다 ----
    def _watch_plan_retry(self, now: float, g: NavGoal, pose, speed) -> list:
        r = self._recovery
        if r.backup_seq is None:
            if now - r.follow_since >= self.p.blocked_after_s:
                self._recovery = None  # planner가 답이 없다: 평소 막힘 감시에 맡긴다
            return []
        if r.wait_until is not None:
            if now < r.wait_until:
                return []
            r.wait_until = None
            return self._nav_follow_again(g, r, now, pose)
        if r.backup_seq == PENDING:
            if self._motion_ended(now, speed):
                return self._nav_backup(r, now)
            if now - r.backup_since >= self.p.retreat_stop_wait_s:
                return self._nav_follow_again(g, r, now, pose)
            return []
        if now - r.backup_since < self.p.backup_time_allowance_s + self.p.backup_result_grace_s:
            return []
        self._backup_running = False
        return [CancelBackUp()] + self._nav_follow_again(g, r, now, pose)
