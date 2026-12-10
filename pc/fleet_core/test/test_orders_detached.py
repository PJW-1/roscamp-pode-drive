"""로봇에서 떨어진 보류 기록(_detached)과 uncertain 세기 (C-01 ② · C-02, 설계 5-1 · 5-2 7 · 9번)."""
from fleet_core.common.commands import (
    CANCELED,
    HELD,
    TRIP_FILLING_PAUSE,
    TRIP_TRANSPORTING,
    ArmFault,
    ArmFillPaused,
    ArmFillProgress,
    ArmFillResult,
    ArmResetCmd,
    OrderRecord,
    ReportOrderCmd,
    ReportTripCmd,
)
from fleet_core.orders.recovery import _count, _DetachedHold
from core_helpers import codes
from test_orders_fill_ship import filling

A2 = OrderRecord("T-1", {"A": 2})


def test_count_adds_every_value_of_every_dict():
    assert _count({"A": 1}, {}, {"A": 2, "B": 3}) == 6
    assert _count({}) == 0


def test_a_removed_robot_leaves_a_detached_hold_with_counts():
    o = filling(OrderRecord("T-1", {"A": 2, "B": 1}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.take_output()
    o.on_robot_removed("r1")
    h = o._detached["T-1"]
    assert isinstance(h, _DetachedHold)
    assert (h.robot, h.reason, h.items, h.placed, h.missing) == (
        "r1", "ROBOT_FAULT", {"A": 2, "B": 1}, {"A": 1}, {})
    assert h.uncertain == {} and h.pending == ""
    assert "T-1" not in o._holds and "T-1" not in [x.order_id for x in o._waiting_orders()]


def test_nothing_placed_but_uncertain_is_a_hold_on_removal():
    o = filling(A2)
    o.on_arm_report(ArmFillResult("r1", False, {}, "PICK_FAILED", uncertain={"A": 1}))
    o.take_output()
    o.on_robot_removed("r1")
    out = o.take_output()
    assert ReportOrderCmd("T-1", "r1", HELD, {}, {"A": 2}, "robot cleared", "ROBOT_FAULT") in out
    assert "ORDER_REQUEUED" not in codes(out) and o._detached["T-1"].uncertain == {"A": 1}


def test_uncertain_adds_up_per_item_over_results():
    o = filling(A2)
    o.on_arm_report(ArmFillResult("r1", False, {}, "PICK_FAILED", uncertain={"A": 1}))
    o.step("r1")  # 다시 묻는다
    o.on_arm_report(ArmFillResult("r1", False, {}, "PICK_FAILED", uncertain={"A": 1}))
    assert o._robots["r1"].order.uncertain == {"A": 2}


def test_force_partial_with_only_uncertain_ships_instead_of_parking():
    o = filling(A2)
    o.on_arm_report(ArmFillResult("r1", False, {}, "PICK_FAILED", uncertain={"A": 1}))
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    out = o.take_output()
    assert out[0] == ArmResetCmd("r1")
    assert ReportTripCmd("T-1", "r1", TRIP_TRANSPORTING, {}, {"A": 2}) in out
    assert not any(isinstance(c, ReportOrderCmd) and c.status == CANCELED for c in out)
    assert "T-1" not in o._parked


def test_recognition_pause_with_uncertain_is_not_parked():
    o = filling(A2)
    o.on_arm_report(ArmFillResult("r1", False, {}, "RECOGNITION_ERROR", uncertain={"A": 1}))
    o.on_arm_report(ArmFillPaused("r1", "workcell", "RECOGNITION_ERROR", "d"))
    out = o.take_output()
    assert ReportTripCmd("T-1", "r1", TRIP_FILLING_PAUSE, {}, {}, "RECOGNITION_ERROR") in out
    assert "T-1" not in o._parked and o._robots["r1"].asked == "paused"


def test_a_detached_hold_off_the_board_is_forgotten():
    o = filling(A2)
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_robot_removed("r1")
    o.take_output()
    assert "T-1" in o._detached
    o.on_order_board("RUN", [A2])
    assert "T-1" in o._detached  # 주문판에 남아 있으면 그대로
    o.on_order_board("RUN", [])
    assert "T-1" not in o._detached


def test_force_ship_on_a_detached_hold_is_still_refused_as_robot_fault():
    """이 작업에서는 떨어진 보류의 강제 출고를 아직 거절한다(버튼 길은 다음 작업)."""
    o = filling(A2)
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_robot_removed("r1")
    o.take_output()
    assert o.on_force_ship("T-1") == (False, "NOT_READY")
    assert o.take_output() == []
