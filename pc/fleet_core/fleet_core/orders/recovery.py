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
    """OrderOrchestrator의 복구 쪽 입력을 모으는 믹스인. 몸통은 뒤 작업이 채운다."""
