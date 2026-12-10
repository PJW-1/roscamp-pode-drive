"""명령 유실(H1 · H2) 재현 판: Nav2(정적 층) + 운동학 노드 + pode_fsm. Gazebo 없음.

  ros2 launch tools/fpcr_bench/bench.launch.py params:=<make_params.py 출력> map:=<open.yaml>
      [namespace:=pode3] [fsm_params:=<pode_fsm 파라미터 덮기 yaml>]

Nav2는 실물처럼 한 컨테이너(component_container_isolated)에 띄운다.
navigate_to_pose 트리는 길 유지 노드가 없어도 되는 기본 트리를 쓴다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = Path(__file__).resolve().parent
TF = [("/tf", "tf"), ("/tf_static", "tf_static")]
NAVIGATION = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def _nodes(context):
    get = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    ns, params, level = get("namespace"), get("params"), get("log_level")
    bt = (Path(get_package_share_directory("pode_nav_config")) / "bt"
          / "navigate_to_pose_w_replanning_and_recovery_goal.xml")
    comps = [
        ComposableNode(package="nav2_map_server", plugin="nav2_map_server::MapServer",
                       name="map_server", namespace=ns,
                       parameters=[params, {"yaml_filename": get("map")}], remappings=TF),
        ComposableNode(package="nav2_controller", plugin="nav2_controller::ControllerServer",
                       name="controller_server", namespace=ns, parameters=[params],
                       remappings=TF),
        ComposableNode(package="nav2_planner", plugin="nav2_planner::PlannerServer",
                       name="planner_server", namespace=ns, parameters=[params], remappings=TF),
        ComposableNode(package="nav2_behaviors", plugin="behavior_server::BehaviorServer",
                       name="behavior_server", namespace=ns, parameters=[params],
                       remappings=TF),
        ComposableNode(package="nav2_bt_navigator", plugin="nav2_bt_navigator::BtNavigator",
                       name="bt_navigator", namespace=ns,
                       parameters=[params, {"default_nav_to_pose_bt_xml": str(bt)}],
                       remappings=TF),
        ComposableNode(package="nav2_lifecycle_manager",
                       plugin="nav2_lifecycle_manager::LifecycleManager",
                       name="lifecycle_manager_localization", namespace=ns,
                       parameters=[{"autostart": True, "node_names": ["map_server"]}]),
        ComposableNode(package="nav2_lifecycle_manager",
                       plugin="nav2_lifecycle_manager::LifecycleManager",
                       name="lifecycle_manager_navigation", namespace=ns,
                       parameters=[{"autostart": True, "node_names": NAVIGATION}]),
    ]
    container = ComposableNodeContainer(
        name="nav2_container", namespace=ns, package="rclcpp_components",
        executable="component_container_isolated", output="screen",
        arguments=["--ros-args", "--log-level", level], composable_node_descriptions=comps,
        # costmap 같은 하위 노드도 읽게 컨테이너 전체에 준다(nav2.launch.py와 같다)
        parameters=[params], remappings=TF)
    kin = ExecuteProcess(cmd=["python3", str(HERE / "kinematic.py"), "--ros-args",
                              "-r", f"__ns:=/{ns}"], output="screen")
    # 스캔이 없는 판이라 시작 자리 확인(기본 켬)은 끈다
    fsm_params = [{"robot_id": ns, "through_controller_id": "FollowPathThrough",
                   "loc_trust": False}]
    if get("fsm_params"):
        fsm_params.append(get("fsm_params"))
    fsm = Node(package="pode_fsm", executable="pode_fsm_node", name="pode_fsm", namespace=ns,
               output="screen", parameters=fsm_params, remappings=TF,
               arguments=["--ros-args", "--log-level", level])
    return [container, kin, fsm]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="pode3"),
        DeclareLaunchArgument("params"),
        DeclareLaunchArgument("map"),
        DeclareLaunchArgument("fsm_params", default_value="",
                              description="pode_fsm 파라미터 덮기 yaml(V2: follow_watch_s 1.0)"),
        DeclareLaunchArgument("log_level", default_value="info"),
        OpaqueFunction(function=_nodes),
    ])
