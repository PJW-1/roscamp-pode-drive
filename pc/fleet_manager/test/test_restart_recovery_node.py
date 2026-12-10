"""fleet 재시작 복구의 노드 배선(RQ-F1 2 · 3 · 6번, C-01 ③): 브리지 대역(board_trips_stub)의 목록 옵션
다섯(--open-trips · --list-delay · --list-reject · --list-no-reply · --list-wrong-epoch)으로 복구 경우를 만든다.

대역은 같은 프로세스에서 띄운다(옵션 값은 생성자 인자로 같은 뜻). 그래프에 참여하므로 로봇 네트워크와 분리된
도메인에서만 돈다.
"""
import json
import os
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")
stub_module = pytest.importorskip("service_bridge.tools.board_trips_stub")

from builtin_interfaces.msg import Time  # noqa: E402
from fleet_interfaces.msg import OpenTrip, OrderItem  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID", "") in ("", "6")
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST",
    reason="set ROS_DOMAIN_ID (not 6) and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first")

RECOVERY = "recovery"


class CountingStub(stub_module.BoardTripsStub):
    """대역 그대로, 목록 · Hello 요청 수만 센다."""

    def __init__(self, *args, **kwargs):
        self.list_asks = []
        self.hellos = 0
        super().__init__(*args, **kwargs)

    async def _on_list_open(self, request, response):
        self.list_asks.append(request.epoch)
        return await super()._on_list_open(request, response)

    def _on_hello(self, request, response):
        self.hellos += 1
        return super()._on_hello(request, response)


class Log:
    """노드 로그를 (수준, 글)로 모은다."""

    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda text, **_kw: self.lines.append((level, str(text)))

    def having(self, level, word):
        return [t for lv, t in list(self.lines) if lv == level and word in t]


def held_trip(robot="pode1"):
    return OpenTrip(trip_id="T-HELD", order_id="O-HELD", trip_index=1, trip_count=1,
                    items=[OrderItem(kind="A", count=1)], status="HELD", reason="FLEET_RESTART",
                    robot_id=robot, placed=[OrderItem(kind="A", count=1)], missing=[],
                    submitted_at=Time(sec=1))


def file_trips(tmp_path):
    """--open-trips FILE: 파일로 줄 수 있는 건(대역은 파일에서 robot_id · placed를 읽지 않는다)."""
    path = tmp_path / "open.json"
    path.write_text(json.dumps([
        {"trip_id": "T-NEW", "items": {"A": 1}, "status": "RECEIVED",
         "submitted_at": "2026-12-11T09:00:00+00:00"},
        {"trip_id": "T-PAUSE", "items": {"A": 2}, "status": "FILLING_PAUSE",
         "submitted_at": "2026-12-11T09:01:00+00:00"},
    ]), encoding="utf-8")
    return stub_module.load_trips(str(path))


@pytest.fixture
def world():
    started = []

    def start(**stub_options):
        rclpy.init(args=["--ros-args", "-p", "robots:=[pode1, pode2]", "-p", "tick_hz:=20.0"])
        fms = FleetManagerNode()
        fms._silent_until = 0.0  # 시작 침묵을 건너뛴다(Hello는 틱에서 나감)
        log = Log()
        fms.get_logger = lambda: log
        stub = CountingStub([], **stub_options)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(fms)
        executor.add_node(stub)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        started.append((executor, thread, fms, stub))
        return fms, stub, log
    yield start
    for executor, thread, fms, stub in started:
        executor.shutdown()
        thread.join(timeout=5)
        stub.destroy_node()
        fms.destroy_node()
    rclpy.try_shutdown()


def wait_for(predicate, timeout_s=15.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def closed(fms):
    return RECOVERY in set(fms._gate)


def test_open_trips_file_and_a_held_trip_are_taken_and_dispatch_opens(world, tmp_path):
    fms, stub, log = world(open_trips=file_trips(tmp_path) + [held_trip("pode1")])
    assert closed(fms), "closed until the list comes"
    assert wait_for(lambda: not closed(fms)), log.lines
    assert stub.list_asks == [1], "called once with the Hello epoch"
    assert fms.core.orchestrator.parked_orders() == ["T-PAUSE"]
    assert fms.core.traffic.status_view("pode1")["fault_reason"] == "BASKET_CHECK"
    assert fms.core.traffic.status_view("pode2")["fault_reason"] == ""
    assert log.having("info", "list_open_trips")


def test_a_list_slower_than_3_s_is_called_again_and_its_late_answer_is_thrown_away(world):
    fms, stub, log = world(open_trips=[held_trip()], list_delay=3.5)
    assert wait_for(lambda: len(stub.list_asks) >= 2), log.lines
    time.sleep(1.5)  # 첫 요청의 답(3.5 s)이 닿을 때를 지난다
    assert closed(fms), "the answer to a call already given up is not used"
    assert fms.core.traffic.status_view("pode1")["fault_reason"] == ""
    assert log.having("info", "no reply")


def test_a_short_delay_is_just_waited_for(world):
    fms, stub, log = world(open_trips=[], list_delay=1.0)
    assert wait_for(lambda: not closed(fms)), log.lines
    assert len(stub.list_asks) == 1


def test_db_errors_are_called_again_with_info_and_then_the_list_is_taken(world):
    fms, stub, log = world(open_trips=[held_trip()], list_reject=2)
    assert wait_for(lambda: not closed(fms)), log.lines
    assert len(stub.list_asks) == 3
    assert len(log.having("info", "DB_ERROR")) == 2
    assert log.having("error", "") == []
    assert fms.core.traffic.status_view("pode1")["fault_reason"] == "BASKET_CHECK"


def test_no_reply_keeps_dispatch_closed_and_calls_again(world):
    fms, stub, log = world(open_trips=[], list_no_reply=True)
    assert wait_for(lambda: len(stub.list_asks) >= 2), log.lines
    assert closed(fms), "no answer is not an empty list"
    assert log.having("info", "no reply")


def test_a_wrong_epoch_is_an_error_and_no_new_hello(world):
    fms, stub, log = world(open_trips=[], list_wrong_epoch=True)
    assert wait_for(lambda: len(stub.list_asks) >= 2), log.lines
    assert closed(fms)
    errors = log.having("error", "INVALID_REQUEST")
    assert errors and "epoch 1" in errors[0]
    assert stub.hellos == 1, "no automatic Hello (F-11)"
