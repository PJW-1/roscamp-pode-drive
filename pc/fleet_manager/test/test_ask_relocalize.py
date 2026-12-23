"""agent_recovery 위치 다시 잡기: AMCL nomotion update를 updates번 청하고, 못 부르면 tick 밖으로 예외를 내지 않는다(그래프 없이)."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("fleet_interfaces")

from fleet_core.common.commands import RelocalizeCmd  # noqa: E402
from fleet_manager.fleet_manager_node import FleetManagerNode  # noqa: E402


def node_with(clients):
    log = MagicMock()
    return SimpleNamespace(_relocalize=clients, get_logger=lambda: log), log


def test_it_asks_amcl_as_many_times_as_the_command_says():
    client = MagicMock()
    client.service_is_ready.return_value = True
    node, _ = node_with({"pode1": client})
    FleetManagerNode._ask_relocalize(node, RelocalizeCmd("pode1", 3))
    assert client.call_async.call_count == 3


def test_a_missing_or_failing_service_is_only_logged():
    down = MagicMock()
    down.service_is_ready.return_value = False
    node, log = node_with({"pode1": down})
    FleetManagerNode._ask_relocalize(node, RelocalizeCmd("pode1", 2))
    FleetManagerNode._ask_relocalize(node, RelocalizeCmd("pode9", 2))  # 끈 채 켜진 노드: 클라이언트 없음
    broken = MagicMock()
    broken.service_is_ready.return_value = True
    broken.call_async.side_effect = RuntimeError("context is shutting down")
    node2, log2 = node_with({"pode1": broken})
    FleetManagerNode._ask_relocalize(node2, RelocalizeCmd("pode1", 2))
    assert not down.call_async.called and broken.call_async.call_count == 1
    assert log.warning.call_count == 2 and log2.warning.call_count == 1
