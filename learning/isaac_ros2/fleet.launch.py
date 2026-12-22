"""Isaac 핑키 한 대 + 진짜 관제: gz.launch.py에서 Gazebo만 뺀 것(관제 · pode_fsm · Nav2는 진짜, central과 팔은 가짜).

    ros2 launch learning/isaac_ros2/fleet.launch.py result_dir:=<폴더>     (fleet_check.sh가 환경을 넣고 부른다)

로봇 토픽과 /clock은 robot_bridge.py(--ns pode1 --arena v7)가 낸다. 인자 값은 gz.launch.py의 기본값과 같다. 다른 것:
- 로봇은 시나리오에 적힌 것만. 한 대라 다른 로봇을 비용 지도에 찍는 층(peer_obstacles)은 끈다.
- 도킹 대역(sim_stand_in)은 띄우지 않는다. 대역은 Fast DDS 설정이 없는 LOCALHOST에서만 도는데 Windows와 이으려면
  둘 다 어긴다. 그래서 Dock은 pode_fsm이 DOCK_UNAVAILABLE로 실패시킨다.
"""

import importlib.util
import os
from pathlib import Path

from fleet_gz_sim import isolation, launch_parts
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
LAYOUT = "v7"
# Windows와 이으려면 있어야 하는 두 가지. WSL이 NAT라 이 PC 밖으로는 나가지 않는다(ros_link.py의 상대 IP 하나뿐)
ALLOWED = ("ROS_AUTOMATIC_DISCOVERY_RANGE", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE")


def _gz_launch():
    """gz.launch.py 모듈. 관제와 가짜들을 띄우는 fleet()을 그대로 쓴다."""
    path = launch_parts.share("fleet_gz_sim") / "launch" / "gz.launch.py"
    spec = importlib.util.spec_from_file_location("gz_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _start(context):
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim.fleet_setup import (
        arena_for,
        check_fits,
        narrow_strips,
        read_scenario,
        start_nodes,
        start_poses,
    )

    found = [p for p in isolation.problems(os.environ) if not p.startswith(ALLOWED)]
    if found:
        raise RuntimeError("\n  ".join(found))
    scenario = LaunchConfiguration("scenario").perform(context)
    result_dir = LaunchConfiguration("result_dir").perform(context)
    site, arena = load_fleet_map(LAYOUT), arena_for(LAYOUT, launch_parts.share("fleet_gz_sim"))
    data = read_scenario(scenario)
    check_fits(data, Path(scenario).name, LAYOUT)
    poses = start_poses(site, start_nodes(site, data))
    robots = list(poses)
    launch_parts.model = lambda *_args, **_kwargs: []  # 로봇은 Isaac에 있다: pode()가 Gazebo에 놓지 않게 한다
    actions = []
    for robot, (x, y, yaw) in poses.items():
        actions += launch_parts.pode(robot, x, y, yaw, nav_map=arena.nav_map, nav_map_fine=arena.nav_map_fine,
                                     keepout_mask=arena.keepout_mask, nav_composition=True, fixed_line_check=False,
                                     narrow_strips=narrow_strips(site), plan_keep=True)
    wait = Node(package="fleet_gz_sim", executable="wait_ready", name="wait_ready", output="screen",
                parameters=[{"robots": robots}])

    def after_wait(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg="로봇이 IDLE이 되지 않아 끝낸다"), Shutdown()]
        return _gz_launch().fleet(scenario, robots, result_dir, monitor=False, layout=LAYOUT, check=False,
                                  record=str(Path(result_dir) / "fleet_record.jsonl"))

    return [*actions, wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value=str(HERE / "one_order.yaml")),
        DeclareLaunchArgument("result_dir"),
        OpaqueFunction(function=_start),
    ])
