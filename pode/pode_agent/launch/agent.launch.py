"""로봇의 복구 에이전트(기본으로 어디서도 켜지 않는다). 주행 노드보다 낮은 우선순위(nice 10)로 돈다.

ros2 launch pode_agent agent.launch.py robot:=pode1 relay_url:=http://<관제 PC>:8765   (환경 변수 AGENT_RELAY_TOKEN)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", description="로봇 이름(이름 공간)"),
        DeclareLaunchArgument("relay_url", default_value="", description="관제 PC의 모델 중계 주소"),
        DeclareLaunchArgument("fake", default_value="false", description="true면 가짜 모델(통신 확인용)"),
        Node(package="pode_agent", executable="agent_node", name="pode_agent", output="screen",
             namespace=LaunchConfiguration("robot"), prefix="nice -n 10",
             parameters=[{"relay_url": ParameterValue(LaunchConfiguration("relay_url"), value_type=str),
                          "fake": ParameterValue(LaunchConfiguration("fake"), value_type=bool)}]),
    ])
