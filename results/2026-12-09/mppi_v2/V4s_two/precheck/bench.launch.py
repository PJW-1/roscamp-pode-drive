"""헤드리스 전역 계획 판: map_server + keepout 두 서버 + planner_server(global_costmap 포함)만.

feat/lattice-hall-2026-12-09의 lattice_prep/bench.launch.py를 베껴 고침(고정 TF를 출발 자리로).
  ros2 launch bench.launch.py params:=<precheck.py가 만든 yaml>
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]
NODES = [("map_server", "nav2_map_server", "map_server"),
         ("keepout_mask_server", "nav2_map_server", "map_server"),
         ("costmap_filter_info_server", "nav2_map_server", "costmap_filter_info_server"),
         ("planner_server", "nav2_planner", "planner_server")]


def generate_launch_description():
    params = LaunchConfiguration("params")
    ns = LaunchConfiguration("namespace")
    acts = [DeclareLaunchArgument("params"), DeclareLaunchArgument("namespace", default_value="pode1")]
    for name, package, executable in NODES:
        acts.append(Node(package=package, executable=executable, name=name, namespace=ns,
                         parameters=[params], remappings=TF_REMAPS, output="screen"))
    # map -> base_footprint 고정(출발 자리). 계획은 use_start로 시작 자세를 직접 준다
    acts.append(Node(package="tf2_ros", executable="static_transform_publisher", name="bench_tf",
                     namespace=ns, remappings=TF_REMAPS, output="screen",
                     arguments=["--x", "0.49", "--y", "0.625", "--yaw", "1.9199",
                                "--frame-id", "map", "--child-frame-id", "base_footprint"]))
    acts.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_bench", namespace=ns, output="screen",
                     parameters=[{"autostart": True, "node_names": [n for n, _, _ in NODES]}]))
    return LaunchDescription(acts)
