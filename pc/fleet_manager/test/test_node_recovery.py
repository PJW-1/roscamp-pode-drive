"""fleet 재시작 복구(C-01 RQ-F1 · F-1 · F-11 · F-18)를 실제 그래프로 본다.

켜질 때 배정을 "mode" · "recovery"로 닫고, Hello로 epoch를 받은 뒤 주문판이 오면 list_open_trips를 부른다.
목록을 받으면 recover_trips · 바구니 확인 대기 표시를 넣은 뒤에야 "recovery"를 지운다.
그래프에 참여하므로 로봇 네트워크와 분리된 도메인에서만 돈다.
"""
import os
import threading
import time
from functools import partial

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_core.common.commands import OpenTripIn  # noqa: E402
from fleet_core.common.contract import to_ros_qos  # noqa: E402
from fleet_core.common.params import REPORT_REPLY_LIMIT_S  # noqa: E402
from fleet_interfaces.action import Dock, MoveTo  # noqa: E402
from fleet_interfaces.msg import (  # noqa: E402
    FleetEvent,
    OpenTrip,
    Order,
    OrderBoard,
    OrderItem,
    RobotState,
    RobotStatusArray,
    SystemMode,
)
from fleet_interfaces.srv import Hello, ListOpenTrips, ReportTrip, SetMode  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402
from fleet_manager.open_trips import ListCaller  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402

pytestmark = pytest.mark.skipif(
    os.environ.get("ROS_DOMAIN_ID", "") in ("", "6")
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST",
    reason="set ROS_DOMAIN_ID (not 6) and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first")

ROBOTS = ("pode1", "pode2")
HOME = {"pode1": "P-1", "pode2": "P-2"}  # 기본은 각자 대기 자리에 있다
EPOCH = 1
LATE_S = 4.0  # 답 없음으로 칠 요청은 이만큼 뒤에야 답한다(한도 3 s를 넘김)


def items(counts):
    return [OrderItem(kind=k, count=c) for k, c in counts.items()]


def trip(trip_id, status="RECEIVED", robot=""):
    return OpenTrip(trip_id=trip_id, order_id=trip_id, status=status, robot_id=robot,
                    items=items({"A": 1}))


class Bridge(Node):
    """브리지 자리: Hello(epoch 1) · ReportTrip · list_open_trips, /system/mode TEST, 주문판 발행."""

    def __init__(self, contract):
        super().__init__("recovery_bridge")
        group = ReentrantCallbackGroup()
        name = contract.name
        self.trips = []
        self.delay_s = 0.0
        self.reject_n = 0  # 처음 이만큼은 DB_ERROR로 거절
        self.no_reply_n = 0  # 처음 이만큼은 LATE_S 뒤에야 답(그 사이 노드는 답 없음으로 침)
        self.wrong_epoch = False  # 늘 INVALID_REQUEST (다른 fleet가 Hello를 한 경우)
        self.hellos = []
        self.list_asked = []  # (받은 시각, epoch)
        self.events = []
        self.robots = []
        self.create_service(Hello, name("hello"), self._on_hello, callback_group=group)
        self.create_service(ReportTrip, name("report_trip"), self._on_trip, callback_group=group)
        self.create_service(ListOpenTrips, name("list_open_trips"), self._on_list,
                            callback_group=group)
        self._board = self.create_publisher(
            OrderBoard, name("order_board"), to_ros_qos(contract.qos("order_board")))
        self._mode = self.create_publisher(
            SystemMode, name("system_mode"), to_ros_qos(contract.qos("system_mode")))
        self.create_subscription(
            FleetEvent, name("events"), self.events.append, to_ros_qos(contract.qos("events")))
        self.create_subscription(
            RobotStatusArray, name("robots"), self.robots.append,
            to_ros_qos(contract.qos("robots")))

    def send_mode(self, mode):
        self._mode.publish(SystemMode(mode=mode))

    def board(self, order_ids):
        orders = [Order(order_id=o, items=items({"A": 1})) for o in order_ids]
        self._board.publish(OrderBoard(run_mode="RUN", orders=orders))

    def _on_hello(self, _request, response):
        self.hellos.append(time.monotonic())
        response.accepted, response.epoch = True, EPOCH
        return response

    @staticmethod
    def _on_trip(_request, response):
        response.accepted, response.result = True, "APPLIED"
        return response

    def _on_list(self, request, response):
        n = len(self.list_asked)
        self.list_asked.append((time.monotonic(), request.epoch))
        time.sleep(LATE_S if n < self.no_reply_n else self.delay_s)
        if self.wrong_epoch or request.epoch != EPOCH:
            response.accepted, response.reason = False, "INVALID_REQUEST"
        elif n < self.reject_n:
            response.accepted, response.reason = False, "DB_ERROR"
        else:
            response.accepted, response.trips = True, list(self.trips)
        return response


class Pode(Node):
    """운반 Pode 둘: 위치 · state를 내고 set_mode를 받아 그 모드를 싣는다. 이동 · 도킹은 곧바로 끝낸다."""

    def __init__(self, contract, poses, states):
        super().__init__("recovery_pode")
        group = ReentrantCallbackGroup()
        name = contract.name
        self.pose = dict(poses)
        self.state = {r: states.get(r, RobotState.STATE_IDLE) for r in ROBOTS}
        self.mode = {r: "UNKNOWN" for r in ROBOTS}
        self._pubs = {r: self.create_publisher(RobotState, name("robot_state", pode=r),
                                               to_ros_qos(contract.qos("robot_state")))
                      for r in ROBOTS}
        self._servers = []
        for r in ROBOTS:
            self.create_service(SetMode, name("robot_set_mode", robot=r),
                                partial(self._on_set_mode, r), callback_group=group)
            self._servers += [
                ActionServer(self, MoveTo, name("move_to", pode=r), partial(self._on_move, r),
                             callback_group=group),
                ActionServer(self, Dock, name("dock", pode=r), self._on_dock,
                             callback_group=group),
            ]
        self.create_timer(0.05, self._publish, callback_group=group)

    def _publish(self):
        for r in ROBOTS:
            msg = RobotState(robot_id=r, state=self.state[r], mode=self.mode[r], boot_id=f"b-{r}")
            msg.pose.x, msg.pose.y = self.pose[r]
            self._pubs[r].publish(msg)

    def _on_set_mode(self, robot, request, response):
        self.mode[robot] = request.mode
        response.accepted, response.request_id = True, request.request_id
        return response

    def _on_move(self, robot, handle):
        self.pose[robot] = (handle.request.target_pose.x, handle.request.target_pose.y)
        handle.succeed()
        return MoveTo.Result(success=True)

    @staticmethod
    def _on_dock(handle):
        handle.succeed()
        return Dock.Result(success=True)


def _spy(calls, real, *args):
    calls.append(args)
    return real(*args)


def _keep(logged, level, text, *_args, **_kwargs):
    # 진짜 로거로 넘기지 않는다(rclpy는 한 줄에서 등급이 바뀌면 거절함)
    logged.append((level, text))


@pytest.fixture
def graph(request):
    # indirect param {"at": {로봇: (노드, dx, dy)}, "states": {로봇: state}}
    opts = getattr(request, "param", {})
    rclpy.init(args=["--ros-args", "-p", f"robots:=[{', '.join(ROBOTS)}]",
                     "-p", "tick_hz:=50.0"])
    fms = FleetManagerNode()
    gate_at_start = fms.core.dispatch_gate
    params = fms.core.params
    # 재시도 간격을 시험에서 셀 수 있게 배수를 1.0으로 고정한다
    fms._open_trips = ListCaller(params.report_retry_s, params.report_retry_max_s,
                                 REPORT_REPLY_LIMIT_S, rand=lambda: 0.5)
    recovered, checks, logged = [], [], []
    fms.core.recover_trips = partial(_spy, recovered, fms.core.recover_trips)
    fms.core.set_basket_check = partial(_spy, checks, fms.core.set_basket_check)
    logger = fms.get_logger()
    for level in ("info", "warning", "error"):
        setattr(logger, level, partial(_keep, logged, level))
    poses = {}
    for robot in ROBOTS:
        node, dx, dy = opts.get("at", {}).get(robot, (HOME[robot], 0.0, 0.0))
        x, y = fms.site.node_pose(node)
        poses[robot] = (x + dx, y + dy)
    bridge = Bridge(fms.contract)
    pode = Pode(fms.contract, poses, opts.get("states", {}))
    executors = [MultiThreadedExecutor(num_threads=4), MultiThreadedExecutor(num_threads=8)]
    executors[0].add_node(fms)
    executors[1].add_node(bridge)
    executors[1].add_node(pode)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in executors]
    for thread in threads:
        thread.start()
    bridge.send_mode("TEST")
    world = type("World", (), {})()
    world.fms, world.bridge, world.pode, world.site = fms, bridge, pode, fms.site
    world.gate_at_start, world.recovered, world.checks, world.logged = (
        gate_at_start, recovered, checks, logged)
    yield world
    for executor, thread in zip(executors, threads, strict=True):
        executor.shutdown()
        thread.join(timeout=5)
    pode.destroy_node()
    bridge.destroy_node()
    fms.destroy_node()
    rclpy.shutdown()


def wait_for(predicate, timeout_s=20.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def recovering(world):
    return "recovery" in world.fms.core.dispatch_gate


def texts(world, level):
    return [text for lv, text in world.logged if lv == level]


def gaps(times):
    return [b - a for a, b in zip(times, times[1:])]


# ---- 켜질 때 닫기와 목록 흐름 ----
def test_dispatch_starts_closed_by_mode_and_recovery(graph):
    assert graph.gate_at_start >= {"mode", "recovery"}


def test_the_list_is_asked_after_hello_and_a_board_then_dispatch_opens(graph):
    graph.bridge.trips = [trip("O-1")]
    graph.bridge.board(["O-1"])
    assert wait_for(lambda: graph.fms.core.dispatch_gate == frozenset()), (
        graph.fms.core.dispatch_gate, graph.bridge.list_asked)
    assert graph.bridge.hellos and graph.bridge.list_asked[0][0] >= graph.bridge.hellos[0]
    assert graph.bridge.list_asked[0][1] == EPOCH
    assert graph.recovered == [(frozenset({"O-1"}),
                                (OpenTripIn("O-1", "RECEIVED", "", "", {"A": 1}, {}, {}),))]
    assert any(t.startswith("recovered epoch 1: 1 open trips, basket check []")
               for t in texts(graph, "info")), graph.logged


def test_no_list_request_before_a_board(graph):
    assert wait_for(lambda: graph.bridge.hellos)
    time.sleep(3.0)
    assert graph.bridge.list_asked == []
    assert recovering(graph)
    assert ("RECOVERY_WAIT board: dispatch closed until the open trips are back (RQ-F1)"
            in texts(graph, "info")), graph.logged


def test_retries_follow_one_two_four_seconds_after_db_errors(graph):
    graph.bridge.reject_n = 3
    graph.bridge.board(["O-1"])
    graph.bridge.trips = [trip("O-1")]
    assert wait_for(lambda: not recovering(graph), 30.0), graph.bridge.list_asked
    asked = [at for at, _ in graph.bridge.list_asked]
    assert len(asked) == 4
    for gap, want in zip(gaps(asked), (1.0, 2.0, 4.0), strict=True):
        assert abs(gap - want) <= 0.2 * want + 0.15, gaps(asked)
    assert sum("refused DB_ERROR, will ask again" in t for t in texts(graph, "info")) == 3
    assert len(graph.recovered) == 1


def test_no_reply_is_retried_and_its_late_answer_is_dropped(graph):
    graph.bridge.no_reply_n = 1
    graph.bridge.trips = [trip("O-1")]
    graph.bridge.board(["O-1"])
    assert wait_for(lambda: not recovering(graph), 30.0), graph.bridge.list_asked
    asked = [at for at, _ in graph.bridge.list_asked]
    assert len(asked) == 2
    # 3 s 한도를 넘겨 버리고, 첫 간격 1 s 뒤 다시 보낸다
    assert REPORT_REPLY_LIMIT_S + 0.8 <= gaps(asked)[0] <= REPORT_REPLY_LIMIT_S + 1.2 + 0.3
    assert any("list_open_trips epoch=1 got no reply in 3 s, will ask again" == t
               for t in texts(graph, "info")), graph.logged
    time.sleep(LATE_S - 1.0)  # 첫 요청의 늦은 답이 올 때를 넘긴다
    assert len(graph.recovered) == 1


def test_invalid_request_logs_an_error_and_keeps_asking_without_a_new_hello(graph):
    graph.bridge.wrong_epoch = True
    graph.bridge.board(["O-1"])
    assert wait_for(lambda: len(graph.bridge.list_asked) >= 2, 15.0), graph.bridge.list_asked
    errors = texts(graph, "error")
    assert any(t.startswith("list_open_trips epoch=1 refused INVALID_REQUEST: another fleet "
                            "may have said Hello") for t in errors), graph.logged
    assert len(graph.bridge.hellos) == 1
    assert recovering(graph)
    assert graph.recovered == []
    # 이 로그는 사건(관리자 알림)으로 내지 않는다
    assert not [e for e in graph.bridge.events
                if "list_open_trips" in e.detail or "INVALID_REQUEST" in e.detail]


def test_an_empty_list_opens_dispatch(graph):
    graph.bridge.board([])
    assert wait_for(lambda: not recovering(graph)), graph.bridge.list_asked
    assert graph.recovered == [(frozenset(), ())]
    assert graph.checks == []


def test_recovery_input_goes_in_once(graph):
    graph.bridge.reject_n = 2
    graph.bridge.trips = [trip("O-1")]
    graph.bridge.board(["O-1"])
    assert wait_for(lambda: not recovering(graph), 30.0), graph.bridge.list_asked
    graph.bridge.board(["O-1", "O-2"])  # 끝난 뒤 온 주문판은 목록을 다시 부르지 않는다
    time.sleep(2.0)
    assert len(graph.recovered) == 1
    assert len(graph.bridge.list_asked) == 3
    assert not [e for e in graph.bridge.events if "RECOVERY_WAIT" in e.detail]


# ---- 바구니 확인 대기 (F-18) ----
@pytest.mark.parametrize("graph", [{"at": {"pode2": ("P-2", 0.0, 0.3)}}], indirect=True)
def test_basket_check_goes_on_the_held_pode_and_podes_off_their_spot(graph):
    graph.bridge.trips = [trip("T-9", status="HELD", robot="pode1")]
    graph.bridge.board(["T-9"])
    assert wait_for(lambda: not recovering(graph)), graph.bridge.list_asked
    assert graph.checks == [("pode1", True), ("pode2", True)]

    def marked():
        rows = graph.bridge.robots[-1].robots if graph.bridge.robots else []
        reasons = {r.robot_id: r.fault_reason for r in rows}
        return reasons.get("pode1") == reasons.get("pode2") == "BASKET_CHECK"
    assert wait_for(marked, 5.0), [(r.robot_id, r.fault, r.fault_reason)
                                   for r in graph.bridge.robots[-1].robots]
    assert any(t.startswith("recovered epoch 1: 1 open trips, basket check ['pode1', 'pode2']")
               for t in texts(graph, "info")), graph.logged


@pytest.mark.parametrize("graph", [{"states": {"pode2": RobotState.STATE_LOCALIZING}}],
                         indirect=True)
def test_a_pode_that_never_left_localizing_waits_for_a_basket_check(graph):
    graph.bridge.board([])
    assert wait_for(lambda: not recovering(graph)), graph.bridge.list_asked
    assert graph.checks == [("pode2", True)]
    assert "pode2" not in graph.fms._first_pose


@pytest.mark.parametrize("graph", [{"at": {"pode2": ("P-2", 0.0, 0.3)},
                                    "states": {"pode2": RobotState.STATE_LOCALIZING}}],
                         indirect=True)
def test_a_pode_on_its_spot_after_localizing_is_free(graph):
    time.sleep(1.0)  # 엉뚱한 자리에서 LOCALIZING을 여러 번 낸다
    assert "pode2" not in graph.fms._first_pose
    graph.pode.pose["pode2"] = graph.site.node_pose("P-2")
    graph.pode.state["pode2"] = RobotState.STATE_IDLE
    assert wait_for(lambda: "pode2" in graph.fms._first_pose, 5.0)
    graph.bridge.board([])
    assert wait_for(lambda: not recovering(graph)), graph.bridge.list_asked
    assert graph.checks == []
    assert graph.fms._first_pose["pode2"] == pytest.approx(graph.site.node_pose("P-2"))
