#!/usr/bin/env bash
# PC 작업공간 빌드(Gazebo 비교 · 예행 · state 읽기에 쓴다). 2~3분 걸린다
source "$(dirname "$(readlink -f "$0")")/env.sh"; W=$RLV_BUILD; mkdir -p "$W"
exec env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 bash -c "source /opt/ros/jazzy/setup.bash && source ~/pinky_deps_ws/install/local_setup.bash && cd '$REPO' &&
 MAKEFLAGS=-j3 nice -n 10 colcon --log-base '$W/log' build --base-paths interfaces pode sim pc config --build-base '$W/build' --install-base '$W/install' --parallel-workers 2 \
 --packages-up-to fleet_gz_sim pode_rl_controller pode_aisle_first pode_plan_keep pode_nav_config pode_fsm --cmake-args -DBUILD_TESTING=OFF --event-handlers console_cohesion- summary+"
