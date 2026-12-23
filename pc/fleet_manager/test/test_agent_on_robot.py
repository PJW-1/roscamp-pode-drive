"""agent_on_robot: 관제 노드가 이름을 적은 로봇과만 에이전트 글을 주고받는다(그래프 없이)."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402
from std_msgs.msg import String  # noqa: E402


def link(robots, transports=("pode1", "pode2")):
    traffic = MagicMock()
    traffic.agent_robots.return_value = robots
    n = SimpleNamespace(core=SimpleNamespace(traffic=traffic), _transports=list(transports), _inbox_group="inbox",
                        _qos=lambda key: f"qos {key}", create_subscription=MagicMock(),
                        create_publisher=MagicMock(side_effect=lambda *a: MagicMock()))
    FleetManagerNode._link_robot_agents(n, lambda key, pode: f"/{pode}/{key}")
    return n, traffic


def test_nothing_is_opened_when_no_robot_is_named():
    n, traffic = link(())
    assert not n.create_publisher.called and not n.create_subscription.called and not traffic.agent_link.called


def test_only_the_named_robot_gets_the_two_topics():
    n, traffic = link(("pode1",))
    n.create_publisher.assert_called_once_with(String, "/pode1/agent_down", "qos agent_down")
    (kind, topic, on_up, qos), kw = n.create_subscription.call_args
    assert (kind, topic, qos, kw) == (String, "/pode1/agent_up", "qos agent_up", {"callback_group": "inbox"})
    on_up(String(data="hello"))
    traffic.agent_link.return_value.assert_called_once_with("pode1", "hello")


def test_each_robot_hears_only_its_own_question():
    n, traffic = link(("pode1", "pode2"))
    pubs = []
    n2 = SimpleNamespace(**{**n.__dict__, "create_publisher": lambda *a: pubs.append(MagicMock()) or pubs[-1]})
    FleetManagerNode._link_robot_agents(n2, lambda key, pode: f"/{pode}/{key}")
    traffic.agent_link.call_args.args[0]("pode2", "ask")
    assert not pubs[0].publish.called and pubs[1].publish.call_args.args[0].data == "ask"


@pytest.mark.parametrize("name", ["pode3", "pode9"])
def test_a_cleaner_or_an_unknown_name_stops_the_start(name):
    with pytest.raises(ValueError, match=name):
        link(("pode1", name))
