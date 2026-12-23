"""복구 에이전트 노드 시험(ROS 2): 노드를 딴 프로세스로 띄워 관제 쪽 창구와 토픽으로 잇고, 도중에 죽여 본다."""
import importlib.util
import os
import subprocess
import sys
import threading
import time

import pytest

os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
rclpy = pytest.importorskip("rclpy")

from fleet_core.agent_recovery import contract as C  # noqa: E402
from fleet_core.agent_recovery.remote import RemoteDesk  # noqa: E402
from pode_agent.agent_node import EVENT  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

DOMAIN = 44
needs_llm = pytest.mark.skipif(not all(importlib.util.find_spec(n) for n in ("strands", "mcp")),
                               reason="strands · mcp are not installed")
SNAP = {"robot": "pode1", "trigger": C.STILL, "pose": {"x": 1.0, "y": 0.5, "yaw_deg": 0.0},
        "clearance_m": {"front": 0.02, "back": 0.4, "left": 0.1, "right": 0.1}, "tried": [], "people": [],
        "others": [], "free_points": [], "in_keepout": False}


class Gate:
    def __init__(self):
        self.calls = []

    def __getattr__(self, tool):
        if tool not in C.TOOLS:
            raise AttributeError(tool)
        return lambda robot, *args: self.calls.append((tool, robot)) or C.ActionResult(C.ACCEPTED, "ok")


def run_node(*params, **env):
    args = ["--ros-args", "-r", "__ns:=/pode1", *(x for p in params for x in ("-p", p))]
    return subprocess.Popen([sys.executable, "-m", "pode_agent.agent_node", *args], stderr=subprocess.PIPE, text=True,
                            env={**os.environ, "ROS_DOMAIN_ID": str(DOMAIN), "AGENT_RELAY_TOKEN": "", **env})


@pytest.fixture
def desk():
    ctx = Context()
    rclpy.init(context=ctx, domain_id=DOMAIN)
    node = rclpy.create_node("fleet_side", context=ctx)
    pub = node.create_publisher(String, "/pode1/agent/down", EVENT)
    d = RemoteDesk(Gate(), timeout_s=5.0, send=lambda robot, text: pub.publish(String(data=text)))
    node.create_subscription(String, "/pode1/agent/up", lambda m: d.deliver("pode1", m.data), EVENT)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    yield d
    ex.shutdown()
    t.join(2.0)
    node.destroy_node()
    rclpy.shutdown(context=ctx)


def wait(check, seconds):
    end = time.monotonic() + seconds
    while not check() and time.monotonic() < end:
        time.sleep(0.05)
    return check()


@needs_llm
def test_the_robot_answers_over_topics_and_its_death_hands_over_to_the_rules(desk):
    proc = run_node("fake:=true")
    try:
        assert wait(lambda: desk.alive("pode1"), 30.0), "the node never said it was ready"
        d = desk.decide(SNAP)
        assert (d.source, d.handoff) == (C.FROM_FAKE, "") and d.action.tool == desk.gateway.calls[0][0]
        assert d.latency_s < 2.0
        proc.kill()
        assert wait(lambda: not desk.alive("pode1"), 5.0)
        t0 = time.monotonic()
        assert desk.decide(SNAP).handoff == C.ERROR and time.monotonic() - t0 < 0.1
        assert len(desk.gateway.calls) == 1
    finally:
        proc.kill()
        proc.wait()


@pytest.mark.parametrize("params, env, why", [
    ((), {}, "relay_url and AGENT_RELAY_TOKEN"),
    (("relay_url:=http://127.0.0.1:1",), {}, "relay_url and AGENT_RELAY_TOKEN"),
    ((), {"AGENT_RELAY_TOKEN": "relay-token-for-tests"}, "relay_url and AGENT_RELAY_TOKEN"),
])
def test_it_never_falls_back_to_the_fake_model_by_itself(params, env, why):
    proc = run_node(*params, **env)
    _, err = proc.communicate(timeout=30)
    assert proc.returncode != 0 and why in err and "relay-token-for-tests" not in err
