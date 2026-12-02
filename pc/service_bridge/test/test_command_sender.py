"""관리 명령 보내기 노드 (설계 4.2 ②~⑦, 4.3): 같은 request_id · 2초 · 5번 · 창 · 재시작 때 이어 보내기."""
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_interfaces.srv import RobotCommand, TripCommand  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from service_bridge.core import intake  # noqa: E402
from service_bridge.core.admin_commands import AdminCommandIn, place_command  # noqa: E402
from service_bridge.core.commands import apply_command  # noqa: E402
from service_bridge.core.types import CommandIn, OrderLine, OrderRequest  # noqa: E402
from service_bridge.ros.bridge_node import BridgeNode  # noqa: E402

DOMAIN = 57


@pytest.fixture
def ros():
    rclpy.init(domain_id=DOMAIN)
    try:
        yield
    finally:
        rclpy.shutdown()


@pytest.fixture
def spin(ros):
    ex = MultiThreadedExecutor(num_threads=8)
    nodes = []

    def add(*ns):
        for n in ns:
            nodes.append(n)
            ex.add_node(n)

    thread = threading.Thread(target=ex.spin, daemon=True)
    thread.start()
    try:
        yield add
    finally:
        ex.shutdown(timeout_sec=2.0)
        thread.join(timeout=3)
        for n in nodes:
            n.destroy_node()


class FakeFleet:
    """가짜 fleet: /fleet/force_partial(TripCommand) · /fleet/fault_resolved(RobotCommand) 서버.

    answer: 받은 순번(0부터) -> (accepted, reason, detail). serve=False면 서버 없음.
    received: (서비스 짧은 이름, request_id, 대상)."""

    def __init__(self, answer=lambda i, req: (True, "", ""), delay=0.0, serve=True):
        self.node = rclpy.create_node(f"fake_fleet_{uuid.uuid4().hex[:8]}")
        self.received = []
        self._answer = answer
        self._delay = delay
        self._lock = threading.Lock()
        if serve:
            group = ReentrantCallbackGroup()
            self.node.create_service(TripCommand, "/fleet/force_partial",
                                     lambda q, r: self._on("force_partial", q.request_id,
                                                           q.trip_id, q, r),
                                     callback_group=group)
            self.node.create_service(RobotCommand, "/fleet/fault_resolved",
                                     lambda q, r: self._on("fault_resolved", q.request_id,
                                                           q.robot_id, q, r),
                                     callback_group=group)

    def _on(self, name, request_id, target, req, res):
        with self._lock:
            i = len(self.received)
            self.received.append((name, request_id, target))
        time.sleep(self._delay)
        res.accepted, res.reason, res.detail = self._answer(i, req)
        res.request_id = request_id
        return res


def _until(cond, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


def _bridge(pool, **kw):
    return BridgeNode(pool, parameter_overrides=[Parameter("mode", value="TEST")], **kw)


def _trip(conn, seeded, robot="pode2"):
    ok = intake.place_order(
        conn, OrderRequest(seeded["account_id"], (OrderLine(seeded["products"]["mentos"], 1),)),
        str(uuid.uuid4()))
    conn.execute("UPDATE trip SET status='HELD', robot_id=%s WHERE trip_id=%s",
                 (robot, ok.trip_ids[0]))
    return ok.trip_ids[0]


def _place(conn, seeded, command="force_partial", target=None):
    key = str(uuid.uuid4())
    if target is None:
        target = _trip(conn, seeded)
    v = place_command(conn, AdminCommandIn(command, key, seeded["accounts"]["admin"], target))
    assert not hasattr(v, "code"), v
    return key, target


def _state(conn, key):
    return conn.execute(
        "select result, final_result, result_detail from admin_action where request_id = %s",
        (key,)).fetchone()


def _final(conn, key):
    return conn.execute("select final_result from admin_action where request_id = %s",
                        (key,)).fetchone()[0]


def _alerts(conn):
    return conn.execute(
        "select count(*) from alert where code = 'COMMAND_UNCONFIRMED'").fetchone()[0]


def test_accepted_reply_is_recorded(spin, pool, conn, seeded):
    key, trip = _place(conn, seeded)
    fleet = FakeFleet()
    bridge = _bridge(pool)
    spin(fleet.node, bridge)
    assert _until(lambda: _state(conn, key)[:2] == ("ACCEPTED", None), 8)
    assert fleet.received == [("force_partial", key, trip)]


def test_rejected_reply_writes_final(spin, pool, conn, seeded):
    key, _ = _place(conn, seeded)
    fleet = FakeFleet(answer=lambda i, req: (False, "NOT_IMPLEMENTED", "주문 쪽 미구현"))
    bridge = _bridge(pool)
    spin(fleet.node, bridge)
    assert _until(lambda: _final(conn, key) == "REJECTED", 8)
    assert _state(conn, key)[2] == "NOT_IMPLEMENTED"
    assert conn.execute("select count(*) from ws_event where type = 'command_result'"
                        ).fetchone()[0] == 1
    time.sleep(1.5)
    assert len(fleet.received) == 1


def test_wake_sends_without_waiting_timer(spin, pool, conn, seeded):
    fleet = FakeFleet()
    bridge = _bridge(pool)
    spin(fleet.node, bridge)
    assert _until(lambda: fleet.node.count_clients("/fleet/force_partial") == 1, 5)
    time.sleep(1.2)
    key, trip = _place(conn, seeded)
    bridge.wake_commands()
    assert _until(lambda: fleet.received == [("force_partial", key, trip)], 0.5)


def test_silent_fleet_gets_five_tries_then_unconfirmed(spin, pool, conn, seeded):
    key, trip = _place(conn, seeded)
    fleet = FakeFleet(delay=3.0)
    bridge = _bridge(pool, command_window_s=30.0)
    spin(fleet.node, bridge)
    assert _until(lambda: _final(conn, key) == "UNCONFIRMED", 25)
    assert fleet.received == [("force_partial", key, trip)] * 5
    assert _alerts(conn) == 1
    time.sleep(2.0)
    assert len(fleet.received) == 5


def test_no_service_is_not_counted_then_rejected(spin, pool, conn, seeded):
    fleet = FakeFleet(serve=False)
    bridge = _bridge(pool, command_window_s=2.0)
    spin(fleet.node, bridge)
    time.sleep(1.5)  # 첫 읽기가 끝난 뒤
    key, _ = _place(conn, seeded)
    bridge.wake_commands()
    assert _until(lambda: _final(conn, key) == "REJECTED", 8)
    assert conn.execute("select data->>'detail' from ws_event where type = 'command_result'"
                        ).fetchone()[0] == "fleet 서비스 없음, 보내지 않음"
    assert _alerts(conn) == 0


def test_inherited_row_without_service_is_unconfirmed_not_rejected(spin, pool, conn, seeded):
    key, _ = _place(conn, seeded)
    fleet = FakeFleet(serve=False)
    bridge = _bridge(pool, command_window_s=2.0)
    spin(fleet.node, bridge)
    assert _until(lambda: _final(conn, key) == "UNCONFIRMED", 8)
    assert _alerts(conn) == 1
    why = conn.execute("select detail->>'why' from alert where code = 'COMMAND_UNCONFIRMED'"
                       ).fetchone()[0]
    assert why == "브리지 재시작"


def test_restart_sweeps_old_rows_and_continues_fresh_ones(spin, pool, conn, seeded):
    a, _ = _place(conn, seeded)
    conn.execute("update admin_action set created_at = now() - interval '20 seconds' "
                 "where request_id = %s", (a,))
    b, trip_b = _place(conn, seeded)
    fleet = FakeFleet()
    spin(fleet.node)
    bridge = _bridge(pool)
    spin(bridge)
    assert _until(lambda: _final(conn, a) == "UNCONFIRMED" and _state(conn, b)[0] == "ACCEPTED", 8)
    assert _alerts(conn) == 1
    assert conn.execute("select detail->>'why' from alert where code = 'COMMAND_UNCONFIRMED'"
                        ).fetchone()[0] == "브리지 재시작"
    assert [r[1] for r in fleet.received] == [b]


def test_fault_resolved_goes_to_its_own_service(spin, pool, conn, seeded):
    key, _ = _place(conn, seeded, "fault_resolved", "arm_left")
    fleet = FakeFleet()
    bridge = _bridge(pool)
    spin(fleet.node, bridge)
    assert _until(lambda: _state(conn, key)[0] == "ACCEPTED", 8)
    assert fleet.received == [("fault_resolved", key, "arm_left")]


def test_report_command_first_stops_resending(spin, pool, conn, seeded):
    key, trip = _place(conn, seeded)
    fleet = FakeFleet(delay=3.0)
    bridge = _bridge(pool)
    spin(fleet.node, bridge)
    assert _until(lambda: len(fleet.received) == 1, 8)
    out = apply_command(pool, CommandIn(key, "force_partial", trip, "ACCEPTED", "", ""),
                        time.monotonic() + 2.5)
    assert out.accepted
    time.sleep(4.0)
    assert len(fleet.received) == 1
    assert _final(conn, key) == "ACCEPTED"
