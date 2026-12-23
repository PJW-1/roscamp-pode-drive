"""pode_fsm.launch.py를 그대로 부르되 Dock 서버만 비켜 둔다(DOCK_STUB=1과 같다). 도킹은 PC 대역이 받는다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch_ros.actions import SetRemap


def generate_launch_description():
    path = os.path.join(get_package_share_directory("pode_fsm"), "launch", "pode_fsm.launch.py")
    return LaunchDescription([GroupAction([
        SetRemap("/pode1/dock", "/pode1/dock_fsm"),
        IncludeLaunchDescription(path, launch_arguments={
            "namespace": "pode1", "loc_trust": "false", "fsm_watch": "true",
            "fsm_hang_dir": os.environ["HANG_DIR"]}.items())])])
