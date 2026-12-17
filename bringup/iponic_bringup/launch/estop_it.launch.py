"""5차 통합 실행: 실제 estop 노드를 먼저 띄운 뒤 가짜 Pode · 가짜 팔 · fleet을 띄운다 (ES-10).

ros2 launch iponic_bringup estop_it.launch.py estop_state_file:=/tmp/it/estop_state.json

5차 실행 순서(설계 7장 "실제 estop 노드 우선"):
  DB -> 이 launch(estop 노드가 먼저) -> 준비 확인 -> 브리지 -> central
브리지와 central은 이 launch가 띄우지 않는다(지금처럼 별도 프로세스, docs/개발_규칙.md 실행 절).

- estop 노드가 먼저 뜬다. pc.launch.py(가짜 Pode · 가짜 팔 · fleet)는 estop 노드 프로세스가 시작된 뒤에 포함한다.
  프로세스 시작은 "준비 완료"가 아니므로 준비는 예행에서 직접 확인한다(Task 9 손 확인 5의 1).
- estop 노드가 죽으면 실행 전체를 끝낸다(정지 길이 없는 채로 로봇만 도는 일이 없게).
- 이 실행은 실제 노드가 있는 연동 시험용이라 estop_required는 true여야 한다(아니면 거절).
  (가짜 로봇(fake-arm) · core-fleet PR 병합 전에는 로봇 쪽이 estop_required를 아직 읽지 않아 효과가 없다.)
  대역(estop_stub) · 가짜 central · 브리지 대역 · 실물 pode_dock은 띄우지 않는다.
- estop_state_file을 비우면 노드 기본값(~/.ros/estop_state.json)을 쓴다. 시험 실행은 임시 경로를 명시한다.
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

DEFAULTS = {
    "estop_state_file": "",
    "estop_http_host": "0.0.0.0",
    "estop_http_port": "8100",
    "estop_required": "true",
    "scenario": "real_three_orders",
    "robots": "pode1 pode2 pode3",
    "fake_robots": "pode1 pode2 pode3",
    "fake_arms": "arm_left arm_right arm_ship",  # none이면 가짜 팔 없음
    "params_file": "",
    "contract_file": "",
}


def estop_it_problems(get) -> list[str]:
    """이 실행을 거절할 이유. 비면 통과."""
    problems = []
    if get("estop_required").lower() != "true":
        problems.append("estop_required must be true: this run uses the real estop node, "
                        "robots must not ignore the stop "
                        "(until the fake-arm / core-fleet PRs merge, robots do not read it yet: no effect)")
    return problems


def include_arguments(get) -> dict[str, str]:
    """pc.launch.py에 넘기는 인자. 고정 값과 받은 인자."""
    return {
        "use_fake": "true",
        "use_sim_clock": "false",
        "fake_central": "false",
        "monitor": "false",
        "bridge_stub": "false",
        "dock_node_robots": "",
        "dock_wait_robots": "",
        "estop_stub": "false",
        "estop_required": get("estop_required"),
        "scenario": get("scenario"),
        "robots": get("robots"),
        "fake_robots": get("fake_robots"),
        "fake_arms": get("fake_arms"),
        "params_file": get("params_file"),
        "contract_file": get("contract_file"),
    }


def build_actions(get) -> list:
    """estop 노드 -> (시작 뒤) pc.launch.py 포함, estop 노드가 죽으면 전체 종료."""
    params = {
        "http_host": get("estop_http_host"),
        "http_port": int(get("estop_http_port")),
    }
    if get("estop_state_file"):
        params["state_file"] = get("estop_state_file")
    estop_node = Node(
        package="estop",
        executable="estop_node",
        name="estop",
        output="screen",
        parameters=[params],
    )
    pc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("iponic_bringup"), "launch", "pc.launch.py"])),
        launch_arguments=include_arguments(get).items(),
    )
    return [
        estop_node,
        RegisterEventHandler(OnProcessStart(target_action=estop_node, on_start=[pc])),
        RegisterEventHandler(OnProcessExit(target_action=estop_node, on_exit=[Shutdown()])),
    ]


def _setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    problems = estop_it_problems(get)
    if problems:
        raise RuntimeError("; ".join(problems))
    return build_actions(get)


def generate_launch_description():
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()]
    return LaunchDescription([*declared, OpaqueFunction(function=_setup)])
