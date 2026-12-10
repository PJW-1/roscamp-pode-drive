"""주문 보류(설계 v2.4): 용량 초과, 하나도 못 담음, 로봇 고장, 팔 고장, 강제 출고."""
from core_helpers import cmds, codes
from fleet_core.common.commands import (
    HOLD_ARM_FAULT,
    HOLD_ROBOT_FAULT,
    DispatchCmd,
    OrderRecord,
    ReleaseCmd,
    RobotFaultCmd,
)
from fleet_core.common.params import load_params
from test_orchestrator import O1, O2, filling, make, only, outbound_goal, swapping

CAPACITY = load_params().basket_capacity
BIG = OrderRecord("O-BIG", {"A": CAPACITY + 1})


def reports(out):
    return cmds(out, "ReportOrderCmd")


def calls(out):
    """이름 없는 WORK 배차(새 주문 호출)."""
    return [c for c in only(out, DispatchCmd) if not c.robot_id]


def fail_fill(core, now, fill, placed_first=None, robot="r1"):
    """채우기를 재시도 한도를 넘게 실패시킨다(재시도는 NOT_READY만). 첫 시도에만 placed_first를 담는다."""
    placed = placed_first or {}
    for _ in range(core.params.move_retry_limit):
        core.on_fill_result(fill.goal_id, False, placed, {}, "NOT_READY")
        placed = {}
        now[0] += core.params.arm_retry_wait_s
        core.step(robot)
        fill = cmds(core.take_output(), "FillCmd")[0]
    core.on_fill_result(fill.goal_id, False, placed, {}, "NOT_READY")
    return core.take_output()


def arm_fault_held(placed_first=None):
    core, now, fill = filling()
    out = fail_fill(core, now, fill, placed_first)
    return core, now, out


def time_out(core, now, limit):
    now[0] += limit + 0.1
    core.check_arm_timeouts(now[0])
    core.take_output()
    now[0] += core.params.robot_timeout_settle_s + 0.1
    core.check_arm_timeouts(now[0])
    return core.take_output()


def full_and_heading_out():
    core, now, fill = filling()
    core.on_fill_result(fill.goal_id, True, {"A": 1}, {})
    goal = outbound_goal(core)
    return core, now, goal


# ---- ① 바구니 용량 초과 ----


def test_an_order_off_the_board_is_forgotten_for_the_capacity_warning():
    core, _ = make([BIG])
    core.take_output()
    core.on_order_board("RUN", [])
    core.on_order_board("RUN", [BIG])
    assert "ORDER_OVER_CAPACITY" in codes(core.take_output())


# ---- ② 하나도 못 담음 ----


# ---- ③ ship_partial 없음 ----


def test_there_is_no_ship_partial_parameter():
    assert not hasattr(load_params(), "ship_partial")


def test_a_short_basket_always_ships_as_partial():
    core, now, goal = full_and_heading_out()
    assert core.robot_view("r1")["basket"] == "FULL"
    core.on_dispatch_result(goal.goal_id, True, "r1")
    core.step("r1")
    swap = cmds(core.take_output(), "SwapCmd")[0]
    core.on_swap_result(swap.goal_id, True, True, True)
    [report] = reports(core.take_output())
    assert (report.status, report.missing, report.hold_reason) == ("PARTIAL", {"C": 1}, "")


# ---- ④ 운반 중 Pode 고장 ----


def test_a_cleared_robot_with_a_filled_basket_holds_the_order():
    core, _, _ = full_and_heading_out()
    core.on_robot_removed("r1")
    out = core.take_output()
    [report] = reports(out)
    assert (report.status, report.hold_reason, report.placed) == (
        "HELD", HOLD_ROBOT_FAULT, {"A": 1})
    assert not calls(out)


# ---- ⑤ 담는 중 Pode 고장 ----


def test_a_clear_during_a_fill_drops_the_arm_and_holds_what_was_placed_so_far():
    core, now, fill = filling()
    core.on_fill_result(fill.goal_id, False, {"A": 1}, {}, "NOT_READY")
    now[0] += core.params.arm_retry_wait_s
    core.step("r1")
    retry = cmds(core.take_output(), "FillCmd")[0]
    core.on_robot_removed("r1")
    out = core.take_output()
    assert [(c.robot, c.goal_id) for c in cmds(out, "CancelCmd")] == [("workcell", retry.goal_id)]
    [report] = reports(out)
    assert (report.status, report.hold_reason, report.placed) == (
        "HELD", HOLD_ROBOT_FAULT, {"A": 1})


# ---- ⑥ 팔 고장 ----


def test_an_arm_past_its_retries_holds_the_order_and_keeps_the_robot_at_the_station():
    core, now, out = arm_fault_held({"A": 1})
    assert "FILL_FAILED" in codes(out)
    assert not only(out, RobotFaultCmd), "the robot is fine"
    assert not only(out, ReleaseCmd)
    [report] = reports(out)
    assert (report.status, report.hold_reason) == ("HELD", HOLD_ARM_FAULT)
    assert (report.placed, report.missing) == ({"A": 1}, {"C": 1})
    assert core.order_of("r1") == "O-001", "still bound"
    now[0] += core.params.arm_retry_wait_s
    core.step("r1")
    assert not core.take_output(), "the arm is not asked again"
    core.on_order_board("RUN", [O1, O2])
    assert len(calls(core.take_output())) == 1, "only O-002 asks for a robot"


def test_an_arm_that_never_answers_holds_the_order_without_a_robot_fault():
    core, now, _ = filling()
    out = time_out(core, now, core.params.fill_timeout_s)
    assert "ARM_NO_RESULT" in codes(out)
    assert not only(out, RobotFaultCmd)
    [report] = reports(out)
    assert (report.status, report.hold_reason) == ("HELD", HOLD_ARM_FAULT)
    assert core.order_of("r1") == "O-001"


def test_an_outbound_arm_past_its_retries_holds_the_order_too():
    core, now, swap = swapping()
    for _ in range(core.params.move_retry_limit):
        core.on_swap_result(swap.goal_id, False, False, False, "GRIPPER")
        now[0] += core.params.arm_retry_wait_s
        core.step("r1")
        swap = cmds(core.take_output(), "SwapCmd")[0]
    core.on_swap_result(swap.goal_id, False, False, False, "GRIPPER")
    out = core.take_output()
    assert not only(out, RobotFaultCmd)
    [report] = reports(out)
    assert (report.status, report.hold_reason, report.placed) == (
        "HELD", HOLD_ARM_FAULT, {"A": 1, "C": 1})
    now[0] += core.params.arm_retry_wait_s
    core.step("r1")
    assert not core.take_output()


def test_a_clear_decides_an_isolated_robot_whose_arm_never_answered():
    core, now, _ = filling()
    core.on_robot_isolated("r1", "GOAL_FAILED")
    core.take_output()
    time_out(core, now, core.params.fill_timeout_s)
    core.on_robot_removed("r1")
    out = core.take_output()
    assert "ORDER_REQUEUED" in codes(out) and not reports(out)


def test_an_order_cut_down_to_fit_under_the_same_id_gets_a_robot():
    core, _ = make([BIG])
    core.take_output()
    core.on_order_board("RUN", [OrderRecord("O-BIG", {"A": 1})])
    assert len(calls(core.take_output())) == 1


# ---- ⑦ 강제 출고 ----


def test_force_ship_of_an_arm_hold_with_items_sends_them_out_and_reports_partial():
    core, now, _ = arm_fault_held({"A": 1})
    assert core.on_force_ship("O-001") == (True, "")
    out = core.take_output()
    [goal] = [c for c in only(out, DispatchCmd) if c.robot_id == "r1"]
    assert goal.station_id == "OUTBOUND"
    assert core.on_force_ship("O-001") == (False, "ORDER_STATE"), "no longer held"
    core.on_dispatch_result(goal.goal_id, True, "r1")
    now[0] += core.params.arm_retry_wait_s
    core.step("r1")
    swap = cmds(core.take_output(), "SwapCmd")[0]
    core.on_swap_result(swap.goal_id, True, True, True)
    [report] = reports(core.take_output())
    assert (report.status, report.placed, report.missing) == ("PARTIAL", {"A": 1}, {"C": 1})


def test_force_ship_of_an_outbound_arm_hold_tries_the_swap_again():
    core, now, swap = swapping()
    for _ in range(core.params.move_retry_limit + 1):
        core.on_swap_result(swap.goal_id, False, False, False, "GRIPPER")
        now[0] += core.params.arm_retry_wait_s
        core.step("r1")
        found = cmds(core.take_output(), "SwapCmd")
        swap = found[0] if found else swap
    assert core.on_force_ship("O-001") == (True, "")
    core.take_output()
    core.step("r1")
    swap = cmds(core.take_output(), "SwapCmd")[0]
    core.on_swap_result(swap.goal_id, True, True, True)
    [report] = reports(core.take_output())
    assert report.status == "SHIPPED", "the basket held the whole order"


def test_force_ship_of_a_finished_order_is_not_held():
    core, _, swap = swapping()
    core.on_swap_result(swap.goal_id, True, True, True)
    core.take_output()
    assert core.on_force_ship("O-001") == (False, "ORDER_STATE")


# ---- 지시서가 정하지 않은 경우(확인 필요) ----


def test_an_outbound_arm_that_fails_the_put_after_the_report_holds_only_the_robot():
    core, now, swap = swapping()
    core.on_swap_result(swap.goal_id, False, True, False, "GRIPPER")
    assert [r.status for r in reports(core.take_output())] == ["SHIPPED"]
    for _ in range(core.params.move_retry_limit):
        now[0] += core.params.arm_retry_wait_s
        core.step("r1")
        swap = cmds(core.take_output(), "SwapCmd")[0]
        core.on_swap_result(swap.goal_id, False, False, False, "GRIPPER")
    out = core.take_output()
    assert "SWAP_FAILED" in codes(out)
    assert not reports(out) and not only(out, RobotFaultCmd)
    now[0] += core.params.arm_retry_wait_s
    core.step("r1")
    assert not core.take_output(), "not asked again"
    core.on_robot_removed("r1")
    assert core._robots["r1"].held == ""
