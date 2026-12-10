"""fleet 재시작 복구의 fleet 몫(RQ-F1 · C-01 ③): 브리지 목록 받기, 바구니 확인 대기, [다시 투입] 넓히기.

목록 건 하나는 adapters.open_trips가 만드는 dict(trip_id · status · reason · robot_id · items ·
placed · missing)이다.
"""
import json

from core_helpers import cmds, codes
from fleet_core.common.commands import OrderRecord, ReportTripCmd
from test_manager import O1, drive, make, status

HELD_ORDER = OrderRecord("H-001", {"A": 1})
SHORT = OrderRecord("O-003", {"A": 2})


def trip(trip_id, status, robot="", reason="", items=None, placed=None, missing=None):
    return {"trip_id": trip_id, "status": status, "reason": reason, "robot_id": robot,
            "items": dict(items or {"A": 1}), "placed": dict(placed or {}),
            "missing": dict(missing or {})}


HELD_R1 = trip("H-001", "HELD", "r1", "FLEET_RESTART", placed={"A": 1})


def ticks(core, n=40):
    out = []
    for _ in range(n):
        out += core.tick()
    return out


def bound(core):
    return {r: core.robot_view(r)["order"] for r in core.traffic.robots}


# ---- 할 일 1: 바구니 확인 대기는 따로 들고, 상태를 낼 때만 fault_reason에 합친다 ----
def test_the_pode_of_a_held_trip_waits_for_a_basket_check_with_no_fault():
    core, _ = make({"r1": "P-1", "r2": "P-2"}, [HELD_ORDER])
    core.on_open_trips([HELD_R1])
    assert (status(core, "r1").fault, status(core, "r1").fault_reason) == ("NONE", "BASKET_CHECK")
    assert (status(core, "r2").fault, status(core, "r2").fault_reason) == ("NONE", "")
    assert core.robot_view("r1")["state"] != "OUT_OF_SERVICE", "it stays on the map"


def test_a_fault_reason_comes_before_the_basket_check():
    core, _ = make({"r1": "P-1"}, [HELD_ORDER])
    core.on_open_trips([HELD_R1])
    core.traffic.on_robot_fault("r1", "NAV_ABORTED")
    assert (status(core, "r1").fault, status(core, "r1").fault_reason) == ("ERROR", "NAV_ABORTED")


def test_comm_loss_shows_its_own_reason_over_the_basket_check():
    core, now = make({"r1": "P-1"}, [HELD_ORDER])
    core.on_open_trips([HELD_R1])
    now[0] = core.params.comm_timeout_s + 0.1
    core.tick()
    assert (status(core, "r1").fault, status(core, "r1").fault_reason) == ("COMM_LOST", "NO_STATE")


def test_a_pode_waiting_for_a_basket_check_takes_no_call():
    core, _ = make({"r1": "P-1", "r2": "P-2"}, [HELD_ORDER, O1])
    core.on_open_trips([HELD_R1, trip("O-001", "RECEIVED")])
    drive(core, ("r1", "r2"), lambda: core.robot_view("r2")["order"] == "O-001")
    out = ticks(core)
    assert bound(core) == {"r1": None, "r2": "O-001"}
    assert not [c for c in cmds(out, "ReportTripCmd") if c.trip_id == "H-001"]


def test_a_cleaner_on_a_held_trip_is_not_marked():
    from fleet_core.common.params import load_params
    from fleet_core.manager import FleetManager
    from test_manager import SITE, report
    core = FleetManager(SITE, load_params(), ["r1", "c1"], lambda: 0.0, cleaners=["c1"])
    report(core, "r1", "P-1")
    report(core, "c1", "P-2")
    core.on_open_trips([trip("H-001", "HELD", "c1", "FLEET_RESTART")])
    assert status(core, "c1").fault_reason == ""


# ---- 할 일 2: [다시 투입]이 바구니 확인 대기 Pode도 받는다 ----
def test_reinstate_takes_a_basket_check_pode_without_clearing_it_first():
    core, _ = make({"r1": "P-1"}, [HELD_ORDER, O1])
    core.on_open_trips([HELD_R1, trip("O-001", "RECEIVED")])
    held = core.zones.held_by("r1")
    assert core.reinstate("r1", "EMPTY", "checked by hand") is True
    assert core.traffic.robot_view("r1")["on_map"], "it stays on the map"
    assert core.zones.held_by("r1") == held, "it keeps its zones"
    assert (core.last_reinstate_code, core.last_reinstate_reason) == ("", "")
    assert (status(core, "r1").fault, status(core, "r1").fault_reason) == ("NONE", "")
    assert core.robot_view("r1")["basket"] == "EMPTY"
    drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-001")


def test_reinstate_with_no_basket_keeps_the_pode_off_orders():
    core, _ = make({"r1": "P-1"}, [HELD_ORDER, O1])
    core.on_open_trips([HELD_R1, trip("O-001", "RECEIVED")])
    assert core.reinstate("r1", "NONE") is True
    assert core.robot_view("r1")["basket"] == "NONE"
    ticks(core)
    assert core.robot_view("r1")["order"] is None


def test_reinstate_refuses_a_basket_check_pode_that_has_a_fault():
    """contract 1.8 Reinstate: 받는 것은 fault NONE인 바구니 확인 대기뿐이다."""
    core, _ = make({"r1": "P-1"}, [HELD_ORDER])
    core.on_open_trips([HELD_R1])
    core.traffic.on_robot_fault("r1", "NAV_ABORTED")
    assert core.reinstate("r1", "EMPTY") is False
    assert core.last_reinstate_code == "NOT_READY"


def test_reinstate_still_refuses_a_working_pode_with_no_basket_check():
    core, _ = make({"r1": "P-1"})
    core.on_open_trips([])
    assert core.reinstate("r1", "EMPTY") is False
    assert core.last_reinstate_code == "NOT_READY"


# ---- 할 일 3: 재시작 때 RECEIVED로 돌아간 건을 몰던 Pode는 빈 로봇이다 ----
def test_the_pode_of_a_trip_put_back_to_received_is_an_empty_robot():
    core, _ = make({"r1": "P-1"}, [O1])
    core.on_open_trips([trip("O-001", "RECEIVED", "r1", "FLEET_RESTART")])
    assert status(core, "r1").fault_reason == ""
    assert core.robot_view("r1")["basket"] == "EMPTY"
    drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-001")


# ---- 할 일 6: 목록으로 복구 ----
def test_a_held_trip_is_never_bound_even_when_it_leaves_and_comes_back_to_the_board():
    core, _ = make({"r1": "P-1", "r2": "P-2"}, [HELD_ORDER])
    core.on_open_trips([HELD_R1])
    ticks(core)
    core.on_order_board("RUN", [])
    core.on_order_board("RUN", [HELD_ORDER])
    out = ticks(core, 80)
    assert bound(core) == {"r1": None, "r2": None}
    assert not cmds(out, "FillCmd")


def test_a_held_trip_with_no_robot_marks_nobody():
    core, _ = make({"r1": "P-1"}, [HELD_ORDER])
    core.on_open_trips([trip("H-001", "HELD", "", "ARM_FAULT")])
    assert status(core, "r1").fault_reason == ""
    ticks(core)
    assert core.robot_view("r1")["order"] is None


def test_a_paused_trip_with_no_robot_waits_for_resume_fill():
    core, _ = make({"r1": "P-1"}, [O1])
    core.on_open_trips([trip("O-001", "FILLING_PAUSE", "", "RECOGNITION_ERROR")])
    ticks(core, 80)
    assert core.robot_view("r1")["order"] is None
    assert core.orchestrator.parked_orders() == ["O-001"]
    accepted, _, _ = core.on_trip_command("resume_fill", "O-001")
    assert accepted is True
    core.on_order_board("RUN", [O1])  # 주문판은 1초마다 다시 온다
    drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-001")


def test_a_received_trip_carries_its_missing_counts_into_the_next_binding():
    core, _ = make({"r1": "P-1"}, [SHORT])
    core.on_open_trips([trip("O-003", "RECEIVED", items={"A": 2}, missing={"A": 1})])
    out = drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-003")
    [assigned] = [c for c in cmds(out, "ReportTripCmd") if c.status == "ASSIGNED"]
    assert assigned == ReportTripCmd("O-003", "r1", "ASSIGNED", {}, {"A": 1})


def test_a_bad_list_is_refused_and_changes_nothing():
    core, _ = make({"r1": "P-1"}, [HELD_ORDER])
    core.on_open_trips([{"trip_id": "", "status": "HELD"}])
    assert "INPUT_REJECTED" in codes(core.tick())
    assert status(core, "r1").fault_reason == ""


def test_the_list_is_recorded_as_an_input():
    core, _ = make({"r1": "P-1"})
    lines = []
    core._write = lines.append
    core.on_open_trips([HELD_R1])
    [line] = [json.loads(x) for x in lines if '"in"' in x]
    assert line["in"] == "on_open_trips" and line["args"] == [[HELD_R1]]


def test_a_board_without_the_listed_trips_does_not_drop_their_recovery():
    """목록이 주문판보다 먼저 와도 재배정 대기 · 확정된 뺀 수가 남는다."""
    core, _ = make({"r1": "P-1"}, [])
    core.on_open_trips([trip("O-001", "FILLING_PAUSE", "", "RECOGNITION_ERROR"),
                        trip("O-003", "RECEIVED", items={"A": 2}, missing={"A": 1})])
    core.on_order_board("RUN", [])
    core.on_order_board("RUN", [O1, SHORT])
    out = drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-003")
    assert core.orchestrator.parked_orders() == ["O-001"]
    [assigned] = [c for c in cmds(out, "ReportTripCmd") if c.status == "ASSIGNED"]
    assert assigned.missing == {"A": 1}


def test_on_open_trips_says_whether_it_took_the_list():
    core, _ = make({"r1": "P-1"})
    assert core.on_open_trips([HELD_R1]) is True
    assert core.on_open_trips([{"trip_id": ""}]) is False


def test_a_restored_paused_trip_aborted_before_the_board_shows_it_is_not_dispatched_later():
    """목록 → 강제 종료 → id 없는 주문판 → 취소 반영 전 주문판에서도 다시 배정하지 않는다."""
    core, _ = make({"r1": "P-1"}, [])
    core.on_open_trips([trip("O-001", "FILLING_PAUSE", "", "RECOGNITION_ERROR")])
    assert core.orchestrator.on_trip_command("abort_trip", "O-001", {})[0]
    core.on_order_board("RUN", [])
    core.on_order_board("RUN", [O1, SHORT])
    drive(core, "r1", lambda: core.robot_view("r1")["order"] == "O-003")
    assert "O-001" not in [r.order_id for r in core.orchestrator._waiting_orders()]


def test_a_listed_trip_already_seen_on_the_board_is_pruned_once_it_leaves():
    core, _ = make({"r1": "P-1"}, [O1, SHORT])
    core.on_open_trips([trip("O-001", "FILLING_PAUSE", "", "RECOGNITION_ERROR"),
                        trip("O-003", "RECEIVED", items={"A": 2}, missing={"A": 1})])
    core.on_order_board("RUN", [])
    assert core.orchestrator.parked_orders() == []
    assert core.orchestrator._carry_missing == {}
