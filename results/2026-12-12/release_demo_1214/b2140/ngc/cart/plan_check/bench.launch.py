"""2026-12-11 사본(원본 origin/feat/lattice-hall-2026-12-09 results/2026-12-09/lattice_prep/bench.launch.py, 고치지 않음).

헤드리스 계획기 판: map_server + keepout 두 서버 + planner_server만 (Gazebo · AMCL · 주행 없음).

  ros2 launch bench.launch.py params:=<bench_params.py 출력>
map -> base_footprint는 고정 TF(P-1 자리). 계획은 use_start로 시작 자세를 직접 준다.
bond_timeout(기본 4.0 = Nav2 기본)은 진단에서만 0.0(끔)으로 준다. 실행 중 Smac 값을 바꾸면 표를 다시
계산하는 동안 heartbeat가 끊겨 lifecycle manager가 모두 내린다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]
NODES = [("map_server", "nav2_map_server", "map_server"),
         ("keepout_mask_server", "nav2_map_server", "map_server"),
         ("costmap_filter_info_server", "nav2_map_server", "costmap_filter_info_server"),
         ("planner_server", "nav2_planner", "planner_server")]


def generate_launch_description():
    params = LaunchConfiguration("params")
    ns = LaunchConfiguration("namespace")
    acts = [DeclareLaunchArgument("params"), DeclareLaunchArgument("namespace", default_value="pode1"),
            DeclareLaunchArgument("bond_timeout", default_value="4.0")]
    for name, package, executable in NODES:
        acts.append(Node(package=package, executable=executable, name=name, namespace=ns,
                         parameters=[params], remappings=TF_REMAPS, output="screen"))
    acts.append(Node(package="tf2_ros", executable="static_transform_publisher", name="bench_tf",
                     namespace=ns, remappings=TF_REMAPS, output="screen",
                     arguments=["--x", "0.12", "--y", "0.10", "--yaw", "1.5708",
                                "--frame-id", "map", "--child-frame-id", "base_footprint"]))
    acts.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_bench", namespace=ns, output="screen",
                     parameters=[{"autostart": True, "node_names": [n for n, _, _ in NODES],
                                  "bond_timeout": ParameterValue(LaunchConfiguration("bond_timeout"),
                                                                 value_type=float)}]))
    return LaunchDescription(acts)
