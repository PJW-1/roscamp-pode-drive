# ---- 로봇에서 떨어진 보류와 복구 (C-01 ② · C-02) ----
"""주문 코어의 복구 쪽 몫. OrderOrchestrator가 OrderRecovery를 물려받는다.

로봇에서 떨어진 보류(설계 5-1): 주문이 Pode 기록(`rec.order`)에 묶여 있지 않은 보류다. 치움 ·
격리가 담은 것이 있는 주문을 Pode에서 떼며 만든 `ROBOT_FAULT` 보류와, 재시작 · 모드 전환 뒤
되살린 보류가 있다. 떼어 낸 뒤에도 끝 보고를 수량으로 만들 수 있게 품목별 수를 `_DetachedHold`로
둔다(`OrderOrchestrator._detached`). 로봇에 묶인 보류는 지금처럼 `_holds[oid] = (robot, reason)`다.
흐름은 같은 폴더의 pseudocode.md에 있다.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from fleet_core.common.commands import (
    FORCE_UNKNOWN_ORDER,
    FORCED_PARTIAL,
    PARTIAL,
    REJECT_ORDER_STATE,
    SHIPPED,
    TRIP_RECEIVED,
    ReportOrderCmd,
)

# 브리지 ReportTrip 답 가운데 보고가 DB에 들어간 것(DUPLICATE는 답을 잃고 다시 보낸 경우). 설계 5-1
_TAKEN = ("APPLIED", "DUPLICATE")


@dataclass
class _DetachedHold:
    """로봇에서 떨어진 보류 한 건(설계 5-1). 주문 id는 `_detached`의 열쇠다."""
    robot: str                 # 원래 Pode(없으면 ""). 보고의 robot과 확인 대기 대상에만 씀
    reason: str                # 보류 사유(ROBOT_FAULT, 되살린 것은 목록의 reason 그대로)
    items: dict[str, int]
    placed: dict[str, int]
    missing: dict[str, int]    # 확정된 뺀 수([보충 불가])
    uncertain: dict[str, int] = field(default_factory=dict)
    pending: str = ""          # 버튼이 낸 보고의 상태(SHIPPED · PARTIAL · RECEIVED), 답을 기다리는 동안


def _count(placed, *more) -> int:
    """모든 dict의 값 합. 담은 수 판단은 늘 `_count(placed, progress, uncertain)`로 센다(설계 5-1)."""
    return sum(sum(d.values()) for d in (placed, *more))


class OrderRecovery:
    """OrderOrchestrator의 복구 쪽 입력을 모으는 믹스인. 몸통은 뒤 작업이 채운다.

    쓰는 OrderOrchestrator 칸: `_detached` · `_revived` · `_final` · `_carry_missing` · `_holds` ·
    `_parked` · `_board` · `_robots` · `_out` · `shipped`, 함수 `_remaining_of` · `_report_received` ·
    `_match_calls`.
    """

    # ---- 떨어진 보류의 버튼 (설계 5-1 표, 5-2 4 · 9번) ----
    def _detached_command(self, command: str, trip_id: str) -> tuple[bool, str, str]:
        """떨어진 보류(`_detached`)에 온 관리자 버튼. command는 force_ship · force_partial · requeue_trip.

        보고만 낸다: Pode · 팔 명령(`_finish_fill` · `_start_outbound` · ArmResetCmd · ReleaseCmd ·
        DispatchCmd)은 내지 않는다(설계 5-1). 주문 코어는 보류 직전 상태를 모르므로 담은 수(담은 수 +
        uncertain)만 본다(4-2). 보고의 답이 오기 전(`pending`)에는 다시 받지 않는다.
        돌려주는 값: (받아들였는지, 거절 코드, 까닭). 낼 수 있는 출력: ReportOrderCmd, ReportTripCmd.
        """
        h = self._detached[trip_id]
        if h.pending:
            return False, REJECT_ORDER_STATE, f"{trip_id}: {h.pending} 보고의 답을 기다리는 중"
        n = _count(h.placed, h.uncertain)
        if command == "requeue_trip":
            if n:
                return False, REJECT_ORDER_STATE, f"{trip_id}: 담은 것이 있어 접수됨으로 되돌리지 않음"
            self._report_received(trip_id, h.missing)
            h.pending = TRIP_RECEIVED
            return True, "", ""
        if not n:
            return False, REJECT_ORDER_STATE, f"{trip_id}: 담은 것이 없음"
        rest = self._remaining_of(h.items, h.placed)
        if command == "force_partial":
            status, end_reason = PARTIAL, FORCED_PARTIAL
        else:
            status, end_reason = (PARTIAL if rest else SHIPPED), ""
        self._out.append(ReportOrderCmd(trip_id, h.robot, status, dict(h.placed), rest, command,
                                        end_reason=end_reason))
        h.pending = status
        return True, "", ""

    def _requeue_unknown(self, trip_id: str) -> tuple[bool, str, str]:
        """`_detached`에 없는 건의 requeue_trip 거절. 주문 코어가 아는 건이면 ORDER_STATE."""
        known = (trip_id in self._holds or trip_id in self._parked
                 or any(o.order_id == trip_id for o in self._board)
                 or any(r.order is not None and r.order.order_id == trip_id
                        for r in self._robots.values()))
        if known:
            return False, REJECT_ORDER_STATE, f"{trip_id}: 로봇에서 떨어진 보류가 아님"
        return False, FORCE_UNKNOWN_ORDER, f"{trip_id}: 모르는 주문"

    def _detached_applied(self, order_id: str, result: str) -> bool:
        """버튼이 낸 보고의 답(설계 5-1 "풀리는 때", 5-2 6번). 기다리던 보고면 처리하고 True.

        되살린 보류(`_revived`)는 APPLIED · DUPLICATE일 때만 풀고, 그 밖(LATE_REPORT · 빈 값)이면
        보류를 두고 다시 누를 수 있게 한다(`_final`에 넣지 않음). 치움 · 격리 보류는 어느 답이든 푼다.
        낼 수 있는 출력: DispatchCmd, CancelDispatchCmd(_match_calls).
        """
        h = self._detached.get(order_id)
        if h is None or not h.pending:
            return False
        if order_id in self._revived and result not in _TAKEN:
            h.pending = ""
            return True
        del self._detached[order_id]
        self._revived.discard(order_id)
        if h.pending == TRIP_RECEIVED:
            # 다시 묶일 때 확정된 뺀 수를 이어 간다(_bind가 꺼냄)
            if h.missing:
                self._carry_missing[order_id] = dict(h.missing)
        else:
            self._final.add(order_id)
            if h.pending in (SHIPPED, PARTIAL):
                self.shipped += 1
        self._match_calls()
        return True
