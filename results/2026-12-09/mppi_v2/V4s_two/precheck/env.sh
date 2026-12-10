#!/usr/bin/env bash
# ROS 환경(시뮬 빌드 install) + 도메인 87 고정 후 인자 명령 실행
set -e
source /opt/ros/jazzy/setup.bash
source /home/ane/gg_build/mppi-v2/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec "$@"
