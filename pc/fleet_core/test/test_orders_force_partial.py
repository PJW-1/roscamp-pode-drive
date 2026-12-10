"""주문 코어 on_trip_command("force_partial") (설계 4.7, D-05f-1 · 2 · 5, Q7 · Q9)."""
import pytest

from fleet_core.common.commands import (
    ArmDropCmd,
    ArmFault,
    ArmFillProgress,
    ArmFillResult,
    ArmResetCmd,
    ArmStationBlocked,
    ArmSwapCmd,
    ArmSwapResult,
    DispatchCmd,
    OrderRecord,
    ReleaseCmd,
    ReportOrderCmd,
    ReportTripCmd,
)
from test_orders_fill_ship import at_outbound, filling, make


def test_force_partial_on_an_arm_fault_hold_ships_as_forced_partial():
    o = filling(OrderRecord("T-1", {"A": 2}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    goal = o._robots["r1"].outbound_goal
    assert o.take_output() == [ArmResetCmd("r1"), DispatchCmd(goal, "OUTBOUND", "r1"),
                               ReportTripCmd("T-1", "r1", "TRANSPORTING", {"A": 1}, {"A": 1})]
    assert "T-1" not in o._holds and o._robots["r1"].held == ""
    o.on_dispatch_result(goal, True, "r1")
    o.step("r1")
    o.take_output()
    o.on_arm_report(ArmSwapResult("r1", True, True))
    assert ReportOrderCmd("T-1", "r1", "PARTIAL", {"A": 1}, {"A": 1}, "",
                          end_reason="FORCED_PARTIAL") in o.take_output()


def test_force_partial_with_everything_placed_is_still_partial():
    o = filling(OrderRecord("T-1", {"A": 1}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    goal = o._robots["r1"].outbound_goal
    o.take_output()
    o.on_dispatch_result(goal, True, "r1")
    o.step("r1")
    o.take_output()
    o.on_arm_report(ArmSwapResult("r1", True, True))
    assert ReportOrderCmd("T-1", "r1", "PARTIAL", {"A": 1}, {}, "",
                          end_reason="FORCED_PARTIAL") in o.take_output()


def test_force_partial_on_a_hold_with_nothing_placed_cancels():
    # Q-27(2026-12-05, 연동 시험 R-2): 보류 · 0개도 담는 중 0개처럼 취소로 끝낸다. 접수됨으로
    # 되돌려 같은 Pode에 바로 다시 묶지 않는다.
    o = filling()
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    assert o.take_output() == [
        ArmResetCmd("r1"),
        ReportOrderCmd("T-1", "r1", "CANCELED", {}, {"A": 1},
                       "nothing could be placed, missing {'A': 1}",
                       end_reason="OPERATOR_ABORT"),
        ReleaseCmd("r1")]
    assert o.order_of("r1") == "" and "T-1" not in o._holds and "T-1" in o._final
    assert o._robots["r1"].held == ""


def test_a_hold_cancelled_by_force_partial_is_not_dispatched_again():
    o = filling()
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.on_trip_command("force_partial", "T-1", {})
    o.take_output()
    # central이 주문판에서 빼기 전에 같은 주문판이 한 번 더 와도 다시 부르지 않는다.
    o.on_order_board("RUN", [OrderRecord("T-1", {"A": 1})])
    assert not any(isinstance(c, (DispatchCmd, ReportTripCmd)) for c in o.take_output())


def test_force_partial_while_filling_with_the_arm_unknown_ships_what_progress_said():
    o = filling(OrderRecord("T-1", {"A": 2}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_arm_report(ArmStationBlocked("WORK", "arm_left state unknown"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    goal = o._robots["r1"].outbound_goal
    assert o.take_output() == [ArmDropCmd("r1", order_id="T-1", bound=1), ArmResetCmd("r1"),
                               DispatchCmd(goal, "OUTBOUND", "r1"),
                               ReportTripCmd("T-1", "r1", "TRANSPORTING", {"A": 1}, {"A": 1})]
    o.on_arm_report(ArmFillResult("r1", True, {"A": 2}))
    assert o.take_output() == [] and o._robots["r1"].order.placed == {"A": 1}


def test_force_partial_while_filling_with_the_arm_unknown_and_nothing_placed_cancels():
    o = filling()
    o.on_arm_report(ArmStationBlocked("WORK", "arm_left state unknown"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    out = o.take_output()
    assert out[:2] == [ArmDropCmd("r1", order_id="T-1", bound=out[0].bound), ArmResetCmd("r1")]
    assert out[2] == ReportOrderCmd("T-1", "r1", "CANCELED", {}, {"A": 1},
                                    "nothing could be placed, missing {'A': 1}",
                                    end_reason="OPERATOR_ABORT")
    assert out[3] == ReleaseCmd("r1")


@pytest.mark.parametrize("block", ["", "arm_left ERROR"])
def test_force_partial_while_filling_with_the_arm_seen_is_refused(block):
    o = filling()
    if block:
        o.on_arm_report(ArmStationBlocked("WORK", block))
    o.take_output()
    ok, code, _ = o.on_trip_command("force_partial", "T-1", {})
    assert (ok, code) == (False, "ORDER_STATE")
    assert o.take_output() == []


def test_force_partial_on_a_transporting_order_is_refused():
    o = filling(OrderRecord("T-1", {"A": 1}))
    o.on_arm_report(ArmFillResult("r1", True, {"A": 1}))
    o.step("r1")
    o.take_output()
    assert o._robots["r1"].basket == "FULL"
    ok, code, _ = o.on_trip_command("force_partial", "T-1", {})
    assert (ok, code) == (False, "ORDER_STATE")
    assert o.take_output() == []


def test_force_partial_on_unknown_or_waiting_orders():
    o = make()
    assert o.on_trip_command("force_partial", "T-9", {})[:2] == (False, "NOT_FOUND")
    o.on_order_board("RUN", [OrderRecord("T-1", {"A": 1})])
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {})[:2] == (False, "ORDER_STATE")


def test_a_second_force_partial_after_the_first_is_refused():
    o = filling(OrderRecord("T-1", {"A": 2}))
    o.on_arm_report(ArmFillProgress("r1", {"A": 1}))
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    assert o.on_trip_command("force_partial", "T-1", {})[0] is True
    o.take_output()
    ok, code, _ = o.on_trip_command("force_partial", "T-1", {})
    assert (ok, code) == (False, "ORDER_STATE")
    assert o.take_output() == []


def test_other_trip_commands_are_not_implemented():
    assert make().on_trip_command("resume_fill", "T-1", {"A": 1}) == (
        False, "NOT_IMPLEMENTED", "주문 쪽 미구현")


def test_force_partial_on_a_swap_hold_resets_the_arm_and_swaps_again():
    o, _ = at_outbound()
    o.step("r1")
    o.take_output()
    o.on_arm_report(ArmFault("r1", "swap", "arm_ship", "boom"))
    o.take_output()
    assert o.on_trip_command("force_partial", "T-1", {}) == (True, "", "")
    assert o.take_output() == [ArmResetCmd("r1")]
    assert "T-1" not in o._holds and o._robots["r1"].held == ""
    o.step("r1")
    assert o.take_output() == [ArmSwapCmd("r1", "OUTBOUND", "T-1", True, True)]
    o.on_arm_report(ArmSwapResult("r1", True, True))
    assert ReportOrderCmd("T-1", "r1", "PARTIAL", {"A": 1}, {}, "",
                          end_reason="FORCED_PARTIAL") in o.take_output()


def test_force_partial_on_a_hold_in_another_stage_is_refused():
    o = filling()
    o.on_arm_report(ArmFault("r1", "fill", "workcell", "boom"))
    o.take_output()
    o._robots["r1"].stage = "OUTBOUND"
    assert o.on_trip_command("force_partial", "T-1", {})[:2] == (False, "ORDER_STATE")
    assert o.take_output() == []
