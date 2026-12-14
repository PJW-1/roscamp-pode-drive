"""aisle_first 노드: 가짜 set_parameters와 clear 서비스를 같은 프로세스에 띄우고
모드가 바뀔 때 요청이 어떤 차례로 오는지 본다(ROS 2 rclpy와 nav2_msgs가 있을 때만).
위치는 TF 대신 고정값을 넣고, 이 프로세스만의 namespace 안에서 돈다.
"""
import os
import time
from dataclasses import replace

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs")

from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav2_msgs.srv import ClearEntireCostmap  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from rcl_interfaces.msg import SetParametersResult  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

NAMESPACE = f"/aisle_first_test_{os.getpid()}"


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def spin_until(executor, done, timeout_s, also=lambda: None):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not done():
        also()
        executor.spin_once(timeout_sec=0.05)
    return done()


def test_mode_changes_set_the_layer_then_clear_in_order(ros):
    from pode_aisle_first.node import AisleFirst
    calls = []
    fake = rclpy.create_node("fake_costmap", namespace=NAMESPACE)

    def on_set(request, response):
        calls.append(("set", request.parameters[0].name, request.parameters[0].value.bool_value))
        response.results = [SetParametersResult(successful=True)]
        return response

    def on_clear(_request, response):
        calls.append(("clear",))
        return response

    plan = fake.create_publisher(Path, "plan", 10)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=0.6), Parameter("plan_timeout_s", value=0.5),
        Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        # 서비스가 아직 없으면 기다렸다가 다음 박자에 낸다
        assert spin_until(executor, lambda: node.state.mode == "detour", 5.0,
                          also=lambda: plan.publish(Path()))
        assert calls == [] and node.ops == [("set", True)]
        fake.create_service(SetParameters, "global_costmap/global_costmap/set_parameters", on_set)
        fake.create_service(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap",
                            on_clear)
        assert spin_until(executor, lambda: calls, 5.0, also=lambda: plan.publish(Path()))
        assert calls == [("set", "obstacle_layer.enabled", True)]
        # plan이 끊기면 주행 끝: 층을 끄고 나서 지운다
        assert spin_until(executor, lambda: len(calls) == 3 and not node.ops, 5.0)
        assert calls[1:] == [("set", "obstacle_layer.enabled", False), ("clear",)]
        assert node.state.mode == "aisle" and node.ops == []
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def path_to(x, y):
    msg = Path()
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y = x, y
    msg.poses = [PoseStamped(), pose]
    return msg


def test_a_plan_to_another_goal_turns_the_layer_off_and_clears(ros):
    from pode_aisle_first.node import AisleFirst
    calls = []
    fake = rclpy.create_node("fake_costmap", namespace=NAMESPACE)

    def on_set(request, response):
        calls.append(("set", request.parameters[0].value.bool_value))
        response.results = [SetParametersResult(successful=True)]
        return response

    def on_clear(_request, response):
        calls.append(("clear",))
        return response

    fake.create_service(SetParameters, "global_costmap/global_costmap/set_parameters", on_set)
    fake.create_service(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap",
                        on_clear)
    plan = fake.create_publisher(Path, "plan", 10)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=1.0), Parameter("plan_timeout_s", value=5.0),
        Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        assert spin_until(executor, lambda: calls == [("set", True)], 5.0,
                          also=lambda: plan.publish(path_to(1.6, 0.55)))
        assert node.state.mode == "detour"
        # 새 goal 뒤에 다시 멈춤으로 판정되어 요청 차례가 바뀌지 않게 멈춤 판정을 길게 둔다
        node.rules = replace(node.rules, stall_s=600.0)
        # 같은 goal의 재계획은 그대로 두고, 끝점이 다른 경로가 오면 층을 끄고 지운다
        assert spin_until(executor, lambda: len(calls) >= 3, 5.0,
                          also=lambda: plan.publish(path_to(0.49, 0.625)))
        assert calls[1:] == [("set", False), ("clear",)]
        assert node.state.mode == "aisle" and node.state.reason == "new goal"
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def test_the_detour_stays_on_without_plans_while_the_goal_is_active(ros):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from pode_aisle_first.node import AisleFirst
    calls = []
    fake = rclpy.create_node("fake_costmap", namespace=NAMESPACE)

    def on_set(request, response):
        calls.append(("set", request.parameters[0].value.bool_value))
        response.results = [SetParametersResult(successful=True)]
        return response

    def on_clear(_request, response):
        calls.append(("clear",))
        return response

    fake.create_service(SetParameters, "global_costmap/global_costmap/set_parameters", on_set)
    fake.create_service(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap",
                        on_clear)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = fake.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status", latched)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=0.6), Parameter("plan_timeout_s", value=0.5),
        Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        # 경로가 한 번도 오지 않아도 goal이 돌고 있으면 주행 중이라 멈춤을 센다
        status.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        assert spin_until(executor, lambda: calls == [("set", True)], 5.0)
        assert node.state.mode == "detour"
        # 경로 없이 plan_timeout_s의 세 배가 지나도 우회가 유지된다
        end = time.monotonic() + 1.5
        spin_until(executor, lambda: time.monotonic() > end, 3.0)
        assert node.state.mode == "detour" and calls == [("set", True)]
        # goal이 끝나면 층을 끄고 지운다
        status.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_ABORTED)]))
        assert spin_until(executor, lambda: len(calls) == 3 and not node.ops, 5.0)
        assert calls[1:] == [("set", False), ("clear",)]
        assert node.state.mode == "aisle" and node.state.reason == "navigation ended"
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def test_a_goal_that_takes_over_ends_the_detour_without_waiting_for_a_plan(ros):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from pode_aisle_first.node import AisleFirst
    calls = []
    fake = rclpy.create_node("fake_costmap", namespace=NAMESPACE)

    def on_set(request, response):
        calls.append(("set", request.parameters[0].value.bool_value))
        response.results = [SetParametersResult(successful=True)]
        return response

    def on_clear(_request, response):
        calls.append(("clear",))
        return response

    def goals(*pairs):
        msg = GoalStatusArray()
        for i, (code, tag) in enumerate(pairs):
            one = GoalStatus(status=code)
            one.goal_info.goal_id.uuid = [tag] * 16
            one.goal_info.stamp.sec = i + 1
            msg.status_list.append(one)
        return msg

    fake.create_service(SetParameters, "global_costmap/global_costmap/set_parameters", on_set)
    fake.create_service(ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap",
                        on_clear)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = fake.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status", latched)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=0.6), Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        status.publish(goals((GoalStatus.STATUS_EXECUTING, 1)))
        assert spin_until(executor, lambda: calls == [("set", True)], 5.0)
        assert node.state.mode == "detour"
        # 새 goal 뒤에 다시 멈춤으로 판정되어 요청 차례가 바뀌지 않게 멈춤 판정을 길게 둔다
        node.rules = replace(node.rules, stall_s=600.0)
        # 새 goal이 앞 goal을 밀어내면 경로가 오기 전에 층을 끄고 지운다
        status.publish(goals((GoalStatus.STATUS_ABORTED, 1), (GoalStatus.STATUS_EXECUTING, 2)))
        assert spin_until(executor, lambda: len(calls) >= 3, 5.0)
        assert calls[1:] == [("set", False), ("clear",)]
        assert node.state.mode == "aisle" and node.state.reason == "new goal"
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def test_people_wait_holds_the_stall_count_until_it_turns_false(ros):
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool

    from pode_aisle_first.node import AisleFirst
    fake = rclpy.create_node("fake_people", namespace=NAMESPACE)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = fake.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status", latched)
    wait = fake.create_publisher(Bool, "people_wait", 10)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=0.6), Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        assert spin_until(executor, lambda: wait.get_subscription_count() > 0, 5.0)
        wait.publish(Bool(data=True))
        assert spin_until(executor, lambda: node.waiting, 5.0)
        status.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        # 사람 멈춤 노드처럼 5 Hz로 계속 내면 people_wait_timeout_s(2.0 s)보다 오래 기다려도 우회하지 않는다
        end = time.monotonic() + 2.6
        beat = [time.monotonic()]

        def keep_waiting():
            if time.monotonic() - beat[0] >= 0.2:
                beat[0] = time.monotonic()
                wait.publish(Bool(data=True))
        spin_until(executor, lambda: time.monotonic() > end, 4.0, also=keep_waiting)
        assert node.state.mode == "aisle" and node.state.wait_t is not None
        wait.publish(Bool(data=False))
        assert spin_until(executor, lambda: node.state.mode == "detour", 5.0)
        assert node.ops == [("set", True)]
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def test_a_people_wait_that_stops_coming_counts_as_false_after_the_timeout(ros):
    # 사람 멈춤 노드가 true를 한 번 내고 죽으면, 2 s 뒤부터 기다림이 아니라 stall_s 뒤 DETOUR로 간다
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool

    from pode_aisle_first.node import AisleFirst
    fake = rclpy.create_node("fake_people", namespace=NAMESPACE)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status = fake.create_publisher(GoalStatusArray, "navigate_to_pose/_action/status", latched)
    wait = fake.create_publisher(Bool, "people_wait", 10)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("stall_s", value=0.6), Parameter("tick_s", value=0.05)])
    node.position = lambda: (1.0, 0.5)
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        assert spin_until(executor, lambda: wait.get_subscription_count() > 0, 5.0)
        status.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        wait.publish(Bool(data=True))
        assert spin_until(executor, lambda: node.waiting, 5.0)
        sent = time.monotonic()
        assert spin_until(executor, lambda: node.state.mode == "detour", 6.0)
        # 2.0 s 동안은 기다림으로 보고 그 뒤 stall_s를 센다(기다리기 전에 센 시간은 0에 가깝다)
        assert time.monotonic() - sent >= 2.0
        assert node.ops == [("set", True)]
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


@pytest.mark.parametrize("value", [0.0, -1.0])
def test_a_people_wait_timeout_that_is_not_positive_is_refused(ros, value):
    from pode_aisle_first.node import AisleFirst
    with pytest.raises(ValueError, match="people_wait_timeout_s"):
        AisleFirst(namespace=NAMESPACE, parameter_overrides=[
            Parameter("people_wait_timeout_s", value=value)])


def test_an_empty_people_wait_topic_subscribes_to_nothing(ros):
    from pode_aisle_first.node import AisleFirst
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("people_wait_topic", value="")])
    try:
        assert not [s for s in node.subscriptions if s.topic_name.endswith("people_wait")]
        assert node.waiting is False
    finally:
        node.destroy_node()


def test_a_request_without_an_answer_is_sent_again_after_the_timeout(ros):
    # 응답이 끝내 안 오는 요청에 묶여 다음 요청(층 끄기)을 영영 못 내면 안 된다
    from rclpy.task import Future

    from pode_aisle_first.node import AisleFirst
    calls = []
    fake = rclpy.create_node("fake_costmap", namespace=NAMESPACE)

    def on_set(request, response):
        calls.append(("set", request.parameters[0].value.bool_value))
        response.results = [SetParametersResult(successful=True)]
        return response

    fake.create_service(SetParameters, "global_costmap/global_costmap/set_parameters", on_set)
    node = AisleFirst(namespace=NAMESPACE, parameter_overrides=[
        Parameter("tick_s", value=0.05), Parameter("request_timeout_s", value=0.3)])
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    executor.add_node(node)
    try:
        assert spin_until(executor, node.set_client.service_is_ready, 5.0)
        # 응답이 유실된 켜기 요청이 걸려 있고, 그 사이 끄기로 바뀌었다
        node.inflight = (("set", True), Future(), node.now_s())
        node.ops = [("set", False)]
        assert spin_until(executor, lambda: calls, 5.0)
        assert calls == [("set", False)]
        assert spin_until(executor, lambda: not node.ops, 5.0)
    finally:
        executor.shutdown()
        node.destroy_node()
        fake.destroy_node()


def test_a_request_timeout_that_is_not_positive_is_refused(ros):
    from pode_aisle_first.node import AisleFirst
    with pytest.raises(ValueError, match="request_timeout_s"):
        AisleFirst(namespace=NAMESPACE, parameter_overrides=[
            Parameter("request_timeout_s", value=0.0)])
