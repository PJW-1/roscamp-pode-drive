"""떨어진 보류의 관리 명령 표 (C-01 설계 5-1).

웹 `admin/state.js` `holdButtons`와 같은 표다. 사례 파일 `web/static/test/hold_buttons_cases.json`을
두 시험(파이썬 · 화면)이 함께 읽어 같음을 지킨다. ROS · DB에 기대지 않는다.

떨어진 보류 = status가 HELD이고 revived이거나 hold_reason이 ROBOT_FAULT.
담은 수 = 품목 qty_placed 합(브리지는 uncertain을 모름, 주문 코어가 다시 보고 ORDER_STATE로 거절).
"""
from dataclasses import dataclass

HOLD_COMMANDS = ("force_ship", "requeue_trip", "force_partial")


@dataclass(frozen=True)
class HoldView:
    status: str
    hold_reason: str | None
    held_from: str | None
    revived: bool
    placed: int

    @staticmethod
    def of(data: dict) -> "HoldView":
        """trip_event_data(DB 함수) 결과에서 만든다."""
        return HoldView(data["status"], data.get("hold_reason"), data.get("held_from"),
                        bool(data.get("revived")),
                        sum(i["qty_placed"] for i in data.get("items") or []))


def hold_buttons(v: HoldView) -> tuple[str, ...] | None:
    """받을 수 있는 명령(force_ship 먼저). 떨어진 보류가 아니면 None(검사하지 않음)."""
    if v.status != "HELD" or not (v.revived or v.hold_reason == "ROBOT_FAULT"):
        return None
    out = []
    if v.held_from == "TRANSPORTING" or v.hold_reason == "ROBOT_FAULT":
        out.append("force_ship")
    if v.held_from != "TRANSPORTING":
        out.append("requeue_trip" if v.placed == 0 else "force_partial")
    return tuple(out)
