"""estop_it.launch.py 시험 (ES-10). 설치본을 ament 색인으로 찾는다."""
import importlib.util
import os

import pytest

pytest.importorskip("launch_ros")
pytest.importorskip("ament_index_python")

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory  # noqa: E402
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, Shutdown  # noqa: E402

DEFAULTS = {
    "estop_state_file": "",
    "estop_http_host": "0.0.0.0",
    "estop_http_port": "8100",
    "estop_required": "true",
    "scenario": "real_three_orders",
    "robots": "pode1 pode2 pode3",
    "fake_robots": "pode1 pode2 pode3",
    "fake_arms": "arm_left arm_right arm_ship",
    "params_file": "",
    "contract_file": "",
}


def defaults(name):
    return DEFAULTS[name]


def _param_texts(node):
    """Node가 가진 파라미터의 글(이름 · 값)을 모은다. launch가 사전을 치환 객체로 바꿔 두므로 내부 칸을 읽는다."""
    texts = []
    # 비공개 칸: launch_ros 버전에 달려 있다(Jazzy의 Node에는 공개 `parameters`가 없음)
    for params in node._Node__parameters:
        for key, value in params.items():
            for part in (*key, *(value if isinstance(value, tuple) else (value,))):
                texts.append(getattr(part, "text", str(part)))
    return texts


@pytest.fixture(scope="module")
def mod():
    try:
        path = os.path.join(get_package_share_directory("iponic_bringup"),
                            "launch", "estop_it.launch.py")
    except PackageNotFoundError:
        pytest.skip("iponic_bringup이 설치되어 있지 않음")
    if not os.path.isfile(path):
        pytest.skip("설치본에 estop_it.launch.py가 없음(빌드 필요)")
    spec = importlib.util.spec_from_file_location("estop_it_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_include_arguments_are_the_fixed_it_set(mod):
    args = mod.include_arguments(defaults)
    assert args["use_fake"] == "true" and args["use_sim_clock"] == "false"
    assert args["fake_central"] == "false" and args["monitor"] == "false"
    assert args["bridge_stub"] == "false"
    assert args["dock_node_robots"] == "" and args["dock_wait_robots"] == ""
    assert args["estop_required"] == "true" and args["estop_stub"] == "false"
    assert args["scenario"] == "real_three_orders"


def test_estop_required_false_is_refused(mod):
    assert mod.estop_it_problems(lambda n: "false" if n == "estop_required" else defaults(n))
    assert mod.estop_it_problems(defaults) == []


def test_estop_node_first_then_pc_after_start_and_shutdown_on_exit(mod):
    actions = mod.build_actions(defaults)
    assert actions[0].node_executable == "estop_node" and actions[0].node_package == "estop"
    handlers = [a for a in actions if isinstance(a, RegisterEventHandler)]
    kinds = {type(h.event_handler).__name__ for h in handlers}
    assert kinds == {"OnProcessStart", "OnProcessExit"}
    exit_handler = next(h for h in handlers if type(h.event_handler).__name__ == "OnProcessExit")
    # 비공개 칸: launch 버전에 달려 있다(Jazzy의 핸들러에는 공개 `entities`가 없음)
    on_exit = exit_handler.event_handler._OnActionEventBase__actions_on_event
    assert any(isinstance(a, Shutdown) for a in on_exit), f"종료 핸들러에 Shutdown이 없음: {on_exit}"
    start_handler = next(h for h in handlers if type(h.event_handler).__name__ == "OnProcessStart")
    on_start = start_handler.event_handler._OnActionEventBase__actions_on_event
    assert any(isinstance(a, IncludeLaunchDescription) for a in on_start), \
        f"시작 핸들러에 pc.launch.py 포함이 없음: {on_start}"
    assert not any(getattr(a, "node_executable", "") == "estop_stub" for a in actions)


def test_estop_state_file_goes_to_node_when_given(mod):
    def get(n):
        return "/tmp/it/estop_state.json" if n == "estop_state_file" else defaults(n)

    node = mod.build_actions(get)[0]
    texts = _param_texts(node)
    assert "state_file" in texts, f"state_file 파라미터가 없음: {texts}"
    assert any(t.startswith("/tmp/it/estop_state.json") for t in texts), f"경로가 없음: {texts}"


def test_estop_state_file_not_passed_when_empty(mod):
    assert "state_file" not in _param_texts(mod.build_actions(defaults)[0])
