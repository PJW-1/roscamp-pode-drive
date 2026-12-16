"""시험용 StandBox 액션 노드: 이름, 진행 단계, 취소, 겹친 요청, 같은 번호 재요청.

세우기 프로세스 자리에는 작은 대역을 쓴다(torch 필요 없음). ROS와 fleet_interfaces가 있을 때만 돈다.
"""
import sys
import threading
import uuid
from importlib.util import find_spec

import pytest

HAS_ROS = find_spec("rclpy") is not None and find_spec("fleet_interfaces") is not None
pytestmark = pytest.mark.skipif(not HAS_ROS, reason="needs ROS 2 and fleet_interfaces")
if HAS_ROS:
    import rclpy
    from action_msgs.msg import GoalStatus
    from fleet_interfaces.action import StandBox
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter

# order_id를 모르는 대역: 기본은 정지 요청을 기다리고, QUICK 파일이 있으면 바로 성공한다.
STAND_IN = """#!{python}
import json, os, sys
say = lambda **e: print(json.dumps(e), flush=True)
open({folder!r} + "/runs", "a").write("x")
say(event="phase", phase="DETECTING")
if os.path.exists({folder!r} + "/quick"):
    say(event="result", success=True, reason="", code="stood", steps=20, stopped=False)
else:
    assert json.loads(sys.stdin.readline()) == {{"stop": True}}
    say(event="result", success=False, reason="STOPPED", code="stop_requested", steps=0, stopped=True)
"""


@pytest.fixture
def ros(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    from arm_stand_box import dev_node
    script = tmp_path / "worker"
    script.write_text(STAND_IN.format(python=sys.executable, folder=str(tmp_path)))
    script.chmod(0o755)
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=97)
    monkeypatch.setattr(dev_node.Node, "__init__", _with_context(
        dev_node.Node.__init__, context, [Parameter("worker_python", value=str(script))]))
    node = dev_node.StandBoxDevNode()
    caller = rclpy.create_node("caller", context=context)
    executor = MultiThreadedExecutor(num_threads=6, context=context)
    executor.add_node(node)
    executor.add_node(caller)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    client = ActionClient(caller, StandBox, "/arm_ship/stand_box")
    assert client.wait_for_server(timeout_sec=10)
    yield client, tmp_path
    node.closing = True
    executor.shutdown(timeout_sec=10)
    thread.join(timeout=10)
    client.destroy()
    node.server.destroy()
    node.destroy_node()
    caller.destroy_node()
    rclpy.shutdown(context=context)


def _with_context(original, context, overrides):
    def init(self, name, **kwargs):
        if name == "stand_box_dev":
            kwargs.update(context=context, parameter_overrides=overrides)
        original(self, name, **kwargs)
    return init


def wait(future, timeout_s=15):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    assert done.wait(timeout_s), "no answer from the action server"
    return future.result()


def send(client, request_id=None):
    phases, started = [], threading.Event()

    def on_feedback(msg):
        phases.append(msg.feedback.phase)
        started.set()

    goal = StandBox.Goal(request_id=request_id or str(uuid.uuid4()), order_id="T1")
    return wait(client.send_goal_async(goal, feedback_callback=on_feedback)), phases, started


def test_a_run_reports_phases_and_success_and_is_not_repeated(ros):
    client, folder = ros
    (folder / "quick").touch()
    request_id = str(uuid.uuid4())
    for _ in range(2):                          # 같은 번호를 다시 보내면 실행하지 않고 같은 답
        handle, phases, _ = send(client, request_id)
        answer = wait(handle.get_result_async())
        assert answer.status == GoalStatus.STATUS_SUCCEEDED and answer.result.success
    assert (folder / "runs").read_text() == "x"


def test_cancel_and_a_second_goal_while_busy(ros):
    client, _ = ros
    handle, phases, started = send(client)
    assert started.wait(10) and phases == ["DETECTING"]
    other, *_ = send(client)
    answer = wait(other.get_result_async())
    assert (answer.status, answer.result.reason) == (GoalStatus.STATUS_ABORTED, "NOT_READY")
    wait(handle.cancel_goal_async())
    answer = wait(handle.get_result_async())
    assert (answer.status, answer.result.reason) == (GoalStatus.STATUS_CANCELED, "CANCELED")


def test_a_config_for_the_real_robot_is_refused(tmp_path, monkeypatch):
    from arm_stand_box import dev_node
    from arm_stand_box.settings import DEFAULT_CONFIG
    config = tmp_path / "real.toml"
    text = DEFAULT_CONFIG.read_text(encoding="utf-8")
    config.write_text(text.replace("allow_real = false", "allow_real = true"), encoding="utf-8")
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=97)
    monkeypatch.setattr(dev_node.Node, "__init__", _with_context(
        dev_node.Node.__init__, context, [Parameter("config_file", value=str(config))]))
    try:
        with pytest.raises(ValueError, match="fake robot only"):
            dev_node.StandBoxDevNode()
    finally:
        rclpy.shutdown(context=context)


def test_the_name_comes_from_the_contract():
    from arm_stand_box.dev_node import action_name
    assert action_name() == "/arm_ship/stand_box"
