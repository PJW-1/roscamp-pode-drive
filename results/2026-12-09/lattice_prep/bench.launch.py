"""헤드리스 계획기 판: map_server + keepout 두 서버 + planner_server만 (Gazebo · AMCL · 주행 없음).

  ros2 launch bench.launch.py params:=<bench_params.py 출력>
map -> base_footprint는 고정 TF(P-1 자리). 계획은 use_start로 시작 자세를 직접 준다.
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
    acts.append(Node(package="tf2_ros", executable="static_transform_publisher", name="bench_tf",
                     namespace=ns, remappings=TF_REMAPS, output="screen",
                     arguments=["--x", "0.12", "--y", "0.10", "--yaw", "1.5708",
                                "--frame-id", "map", "--child-frame-id", "base_footprint"]))
    acts.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_bench", namespace=ns, output="screen",
                     parameters=[{"autostart": True, "node_names": [n for n, _, _ in NODES]}]))
    return LaunchDescription(acts)
