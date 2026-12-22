"""Isaac 핑키 한 대 + 진짜 관제: gz.launch.py에서 Gazebo만 뺀 것(관제 · pode_fsm · Nav2는 진짜, central과 팔은 가짜).

    ros2 launch learning/isaac_ros2/fleet.launch.py result_dir:=<폴더>     (fleet_check.sh가 환경을 넣고 부른다)

로봇 토픽과 /clock은 robot_bridge.py(--ns pode1 --arena v7)가 낸다. 인자 값은 gz.launch.py의 기본값과 같다. 다른 것:
- 로봇은 시나리오에 적힌 것만. 한 대라 다른 로봇을 비용 지도에 찍는 층(peer_obstacles)은 끈다.
- 도킹 대역(sim_stand_in)은 띄우지 않는다. 대역은 Fast DDS 설정이 없는 LOCALHOST에서만 도는데 Windows와 이으려면
  둘 다 어긴다. 그래서 Dock은 pode_fsm이 DOCK_UNAVAILABLE로 실패시킨다.
agent:=fake · llm이면 막힌 로봇을 에이전트가 맡는다(feat/agent-recovery의 빌드에서만, agent_check.sh). off면 룰 복구만.
"""

import importlib.util
import json
import os
import re
import sys
import time
from pathlib import Path

import yaml
from fleet_gz_sim import isolation, launch_parts
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ros_link  # noqa: E402

LAYOUT = "v7"
# Windows와 이으려면 있어야 하는 것. ros_link가 이번 판에 넣은 값 그대로일 때만 isolation의 지적에서 뺀다
ALLOWED = ("ROS_AUTOMATIC_DISCOVERY_RANGE", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE")


def _gz_launch():
    """gz.launch.py 모듈. 관제와 가짜들을 띄우는 fleet()을 그대로 쓴다."""
    path = launch_parts.share("fleet_gz_sim") / "launch" / "gz.launch.py"
    spec = importlib.util.spec_from_file_location("gz_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def agent_params(agent: str, env_dir: str, out: Path) -> str:
    """관제 값 파일에서 에이전트 켜기만 바꾼 사본. .env는 llm일 때만 env_dir에서 읽는다(fake는 .env가 없는 결과 폴더를 준다)."""
    from fleet_core.fleet_map.fleet_map import DATA

    text = (Path(DATA) / "fleet_params.yaml").read_text(encoding="utf-8")
    for key, new in {"agent_recovery": "true", "agent_fake": str(agent == "fake").lower(), "agent_run_id": f'"{out.name}"',
                     "agent_memory_path": f'"{out}/agent_memory.jsonl"',
                     "agent_env_dir": f'"{env_dir if agent == "llm" else out}"'}.items():
        text, n = re.subn(rf"(?m)^{key}:.*$", lambda _, line=f"{key}: {new}": line, text)
        if n != 1:
            raise RuntimeError(f"{key} is not in this build's fleet_params.yaml: agent:=fake needs the agent build")
    (out / "fleet_params.yaml").write_text(text, encoding="utf-8")
    return str(out / "fleet_params.yaml")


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

    def value(name):
        return LaunchConfiguration(name).perform(context)

    ros_link.require_link(os.environ.get("ROS_DOMAIN_ID"), value("peer"))
    found = ros_link.profile_problems(os.environ, value("peer"), Path(value("profile")))
    found += [p for p in isolation.problems(os.environ) if not p.startswith(ALLOWED)]
    if found:
        raise RuntimeError("\n  ".join(found))
    scenario, result_dir = value("scenario"), value("result_dir")
    site, arena = load_fleet_map(LAYOUT), arena_for(LAYOUT, launch_parts.share("fleet_gz_sim"))
    data = read_scenario(scenario)
    check_fits(data, Path(scenario).name, LAYOUT)
    poses = start_poses(site, start_nodes(site, data))
    robots = list(poses)
    launch_parts.model = lambda *_args, **_kwargs: []  # 로봇은 Isaac에 있다: pode()가 Gazebo에 놓지 않게 한다
    agent = value("agent")
    if agent not in ("off", "fake", "llm"):
        raise RuntimeError(f"agent must be off, fake or llm, got {agent!r}")
    on = agent != "off"
    params = agent_params(agent, value("agent_env_dir"), Path(result_dir)) if on else ""
    after = {"nav_after": yaml.safe_load(Path(value("nav_after")).read_text())} if value("nav_after") else {}
    actions = []
    for robot, (x, y, yaw) in poses.items():
        actions += launch_parts.pode(robot, x, y, yaw, nav_map=arena.nav_map, nav_map_fine=arena.nav_map_fine,
                                     keepout_mask=arena.keepout_mask, nav_composition=True, fixed_line_check=False,
                                     narrow_strips=narrow_strips(site), plan_keep=True,
                                     **({"agent_guard": True} if on else {}), **after)
    wait = Node(package="fleet_gz_sim", executable="wait_ready", name="wait_ready", output="screen",
                parameters=[{"robots": robots}])

    def after_wait(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg="로봇이 IDLE이 되지 않아 끝낸다"), Shutdown()]
        return _gz_launch().fleet(scenario, robots, result_dir, monitor=False, layout=LAYOUT, check=False, params_file=params,
                                  record=str(Path(result_dir) / "fleet_record.jsonl"))

    def note_exit(event, _context):  # 이동 중에 죽은 노드를 fleet_check.py가 찾는다
        with (Path(result_dir) / "exits.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps({"wall": time.time(), "name": event.process_name, "code": event.returncode}) + "\n")

    watch = ExecuteProcess(cmd=["python3", str(HERE / "topic_watch.py"), robots[0], str(Path(result_dir) / "topics.jsonl")],
                           name="topic_watch", output="screen")
    return [RegisterEventHandler(OnProcessExit(on_exit=note_exit)), *actions, watch, wait,
            RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value=str(HERE / "one_order.yaml")),
        DeclareLaunchArgument("result_dir"),
        DeclareLaunchArgument("peer", description="ros_link.py에 준 Windows 쪽 주소"),
        DeclareLaunchArgument("profile", description="ros_link.py가 이번 판에 쓴 Fast DDS 설정 파일"),
        DeclareLaunchArgument("agent", default_value="off", description="off, fake(가짜 모델), llm"),
        DeclareLaunchArgument("agent_env_dir", default_value="", description="llm일 때 .env가 있는 폴더"),
        DeclareLaunchArgument("nav_after", default_value="", description="Nav2 값에 맨 끝으로 덮을 yaml(agent_check.sh가 만든다)"),
        OpaqueFunction(function=_start),
    ])
