"""보류 · 멈춤 운반 건에 무엇을 할지의 제안 (docs/agentic_fleet_2026-12-23.md 4절).

고를 수 있는 명령을 구하고, 제안(모델 · 규칙)을 보낼 수 있는지 검사한다. 명령은 여기서 내지 않는다:
관리자가 승인하면 지금 버튼과 같은 길(core/admin_commands.place_command)로 나간다.
t = 운반 건 자료(DB 함수 trip_event_data의 모양). 화면 `admin/state.js` tripButtons와 같은 버튼 규칙이다.
종류(kind)는 화면 버튼의 이름이라 resume_fill([담기 재개])과 mark_missing([보충 불가])을 나눈다.
ROS · DB · 모델에 기대지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

from service_bridge.core.hold_buttons import HoldView, hold_buttons

RESUME, MARK, PARTIAL = "resume_fill", "mark_missing", "force_partial"


@dataclass(frozen=True)
class Advice:
    kind: str                                        # options()가 내는 이름 중 하나
    mark_missing: dict[int, int] = field(default_factory=dict)  # product_id → 뺄 수(MARK 전용)
    reason: str = ""                                 # 까닭 한 문장
    look_at: str = ""                                # 승인하기 전에 사람이 눈으로 볼 것
    source: str = ""                                 # rule · llm · fake
    state: tuple = ()                                # 제안을 만든 때의 상태(stamped). 비면 견주지 않음


# ---- 지금 상태 ----
def remaining(t: dict) -> dict[int, int]:
    """상품마다 남은 수 = 주문 - 담음 - 뺌. 0 이하는 뺀다."""
    left = {i["product_id"]: i["qty_ordered"] - i["qty_placed"] - i["qty_missing"]
            for i in t.get("items") or []}
    return {k: n for k, n in left.items() if n > 0}


def state_of(t: dict) -> tuple:
    keys = ("trip_id", "status", "robot_id", "hold_reason", "pause_reason", "held_from", "revived")
    items = sorted((i["product_id"], i["qty_ordered"], i["qty_placed"], i["qty_missing"])
                   for i in t.get("items") or [])
    return (*(t.get(k) for k in keys), tuple(items))


def options(t: dict, arm_unknown: bool = False) -> tuple[str, ...]:
    """관리자가 지금 누를 수 있는 버튼 이름. 없으면 빈 튜플."""
    status = t.get("status")
    if status == "HELD":
        detached = hold_buttons(HoldView.of(t))
        return (PARTIAL,) if detached is None else detached
    if status == "FILLING_PAUSE":
        return (RESUME, MARK) if remaining(t) else (RESUME,)
    return (PARTIAL,) if status == "FILLING" and arm_unknown else ()


def only_choice(t: dict, arm_unknown: bool = False) -> Advice | None:
    """고를 것이 하나뿐이면 그 제안(모델에 묻지 않는다). 없거나 둘 이상이면 None."""
    names = options(t, arm_unknown)
    return Advice(names[0], source="rule") if len(names) == 1 else None


# ---- 제안 검사: 화면이 보내지 않을 것은 여기서 막는다. 보낼 수 있으면 빈 글 ----
def stamped(t: dict, advice: Advice) -> Advice:
    return replace(advice, state=state_of(t))


def check(t: dict, advice: Advice, arm_unknown: bool = False) -> str:
    if advice.state and advice.state != state_of(t):
        return "the trip changed after this advice"
    names = options(t, arm_unknown)
    if advice.kind not in names:
        return f"{advice.kind} is not an option now {names}"
    if advice.kind != MARK:
        return "only mark_missing takes items" if advice.mark_missing else ""
    if not advice.mark_missing:
        return "mark_missing has no items"
    left = remaining(t)
    for item, n in advice.mark_missing.items():
        if type(n) is not int or n <= 0:
            return f"bad count {item}={n}"
        if n > left.get(item, 0):
            return f"{item}={n} is over the remaining {left.get(item, 0)}"
    return ""


def command(advice: Advice) -> tuple[str, dict[int, int]]:
    """버튼이 보내는 (명령, 뺄 상품). [보충 불가]는 resume_fill에 뺄 상품을 실은 것이다."""
    return (RESUME if advice.kind == MARK else advice.kind), dict(advice.mark_missing)


# ---- 견줄 규칙 둘(모델이 이들보다 나아야 쓴다, 설계 5절) ----
def rule_first(t: dict, arm_unknown: bool = False) -> Advice | None:
    """늘 첫 버튼."""
    names = options(t, arm_unknown)
    return Advice(names[0], source="rule") if names else None


def rule_stock(t: dict, stock: dict[int, int], arm_unknown: bool = False) -> Advice | None:
    """재고가 남은 수보다 모자란 만큼만 빼고 이어 간다. 뺄 것을 고를 수 없는 건은 첫 버튼."""
    short = {k: n - max(stock.get(k, 0), 0) for k, n in remaining(t).items() if stock.get(k, 0) < n}
    if short and MARK in options(t, arm_unknown):
        return Advice(MARK, short, source="rule")
    return rule_first(t, arm_unknown)
