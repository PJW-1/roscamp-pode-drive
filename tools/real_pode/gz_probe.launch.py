import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

ARGS = {
    "namespace": ("pode1", "로봇 이름"),
    "layout": ("v7", "월드 배치"),
    "gui": ("false", "Gazebo 화면"),
    "x": ("5.0", "놓는 자리 x(경기장 밖 빈 바닥, 바닥은 원점 가운데 20 m)"),
    "y": ("5.0", "놓는 자리 y"),
    "yaw": ("0.0", "방향(rad)"),
    "cmd_response": ("", "비면 끔. v_delay=0.03,v_tau=0.05,w_delay=0.02,w_tau=0.06,v_deadband=0"
                         " 형식이면 /<ns>/cmd_vel을 지연+1차 응답으로 거른 /<ns>/cmd_vel_gz를"
                         " Gazebo에 넘긴다"),
    "angular_accel": ("", "비면 모델 기본(각가속도 한계 2.0). rad/s² 값이면 각가속도 한계만 그 값으로"),
}


def _start(context):
    from fleet_gz_sim import launch_parts
    from fleet_gz_sim.fleet_setup import arena_for, layout_of
    from fleet_gz_sim.isolation import require_isolated
    from rclpy import get_rmw_implementation_identifier

    require_isolated(os.environ, rmw=get_rmw_implementation_identifier(), workdir=Path.cwd())

    def value(name):
        return LaunchConfiguration(name).perform(context)

    ns = value("namespace")
    arena = arena_for(layout_of(value("layout")), launch_parts.share("fleet_gz_sim"))
    # ---- 월드, 브리지, 모델만(Nav2·pode_fsm 없음) ----
    response = launch_parts.cmd_response_nodes(ns, value("cmd_response"))
    return [*launch_parts.world(value("gui").lower() in ("true", "1"), arena.world),
            launch_parts.bridge([ns], cmd_response=bool(response)),
            *response,
            *launch_parts.model(ns, float(value("x")), float(value("y")), float(value("yaw")),
                                angular_accel=(float(value("angular_accel"))
                                               if value("angular_accel") else None))]


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in ARGS.items()),
        OpaqueFunction(function=_start),
    ])
