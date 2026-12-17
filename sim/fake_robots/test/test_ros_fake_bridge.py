"""가짜 브리지가 브리지처럼 /system/mode를 한 번 낸다.

관제는 모드를 받기 전 배정을 닫는다(RQ-F2).
"""
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces.msg")

import rclpy.node  # noqa: E402
from conftest import CONTRACT, wait_until  # noqa: E402
from fleet_core.common.contract import load_contract, to_ros_qos  # noqa: E402
from fleet_interfaces.msg import OpenTrip, Order, OrderBoard, OrderItem, SystemMode  # noqa: E402
from fleet_interfaces.srv import ListOpenTrips  # noqa: E402

C = load_contract(CONTRACT)


def modes_seen(harness, name, **params):
    from fake_robots.fake_bridge_node import FakeBridgeNode
    harness.add(FakeBridgeNode(parameter_overrides=harness.params(**params)))
    # 대역이 먼저 냈어도 LATCHED라 늦게 붙은 쪽도 받는다
    probe = harness.add(rclpy.node.Node(name))
    seen = []
    probe.create_subscription(SystemMode, C.name("system_mode"), seen.append,
                              to_ros_qos(C.qos("system_mode")))
    return seen


def test_the_fake_bridge_sends_the_test_mode_once_latched(harness):
    seen = modes_seen(harness, "mode_probe_default")
    assert wait_until(lambda: seen, 5.0)
    assert [m.mode for m in seen] == ["TEST"]


def test_the_fake_bridge_can_send_normal_or_nothing(harness):
    normal = modes_seen(harness, "mode_probe_normal", system_mode="NORMAL")
    assert wait_until(lambda: normal, 5.0) and normal[-1].mode == "NORMAL"


def test_an_empty_mode_sends_nothing_and_a_wrong_one_is_refused(harness):
    from fake_robots.fake_bridge_node import check_mode
    with pytest.raises(ValueError):
        check_mode("FAST")
    seen = modes_seen(harness, "mode_probe_empty", system_mode="")
    assert not wait_until(lambda: seen, 1.0)


# ---- 열린 운반 건: 정해 준 목록이 없으면 주문판을 따라 한다(팀 board_trips_stub과 같음) ----
def test_the_open_trips_follow_the_order_board(harness):
    """빈 목록으로 답하면 관제가 켜지기 전에 올라온 주문을 끝난 건으로 본다."""
    from fake_robots.fake_bridge_node import FakeBridgeNode
    bridge = harness.add(FakeBridgeNode(parameter_overrides=harness.params()))
    probe = harness.add(rclpy.node.Node("open_trips_probe"))
    client = probe.create_client(ListOpenTrips, C.name("list_open_trips"))
    assert client.wait_for_service(10.0)

    def ask():
        fut = client.call_async(ListOpenTrips.Request(epoch=1))
        assert wait_until(fut.done, 5.0)
        return fut.result()

    before = ask()
    assert (before.accepted, before.reason, list(before.trips)) == (False, "DB_ERROR", [])
    board = probe.create_publisher(OrderBoard, C.name("order_board"), to_ros_qos(C.qos("order_board")))
    items = [OrderItem(kind="A", count=2)]
    board.publish(OrderBoard(run_mode="RUN", orders=[Order(order_id="O-1", items=items)]))
    assert wait_until(lambda: ask().accepted, 5.0)
    trips = ask().trips
    assert [(t.trip_id, t.order_id, t.status, list(t.items)) for t in trips] == [
        ("O-1", "O-1", "RECEIVED", items)]
    board.publish(OrderBoard(run_mode="RUN", orders=[]))
    assert wait_until(lambda: not ask().trips, 5.0)  # 끝난 주문은 주문판에서 빠진다
    bridge.open_trips = [OpenTrip(trip_id="T-9", status="HELD")]
    assert [t.trip_id for t in ask().trips] == ["T-9"]
