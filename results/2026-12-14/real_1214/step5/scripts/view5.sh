#!/usr/bin/env bash
# 5단계 관제 화면: fleet_view(fleet_gz_sim)를 덧씌운 fleet_core 470f1d03의 v7 지도로 띄운다. 로봇 자세는 관제 상태(pose_source fleet)
# RViz는 이미 /fleet_view/markers를 본다(rviz_config.py). 로봇에는 아무것도 보내지 않는다
cd ~/ros2camp/wt/c-1214-pc || exit 1
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
source tools/real_pode/pc_env.sh || exit 1
source ~/real_1214/step5/install_route/setup.bash || exit 1
python3 -c "
import fleet_core; from fleet_core.traffic.site import load_site
assert fleet_core.__file__.startswith('/home/ane/real_1214/step5/install_route/'), fleet_core.__file__
print('fleet_view 지도: O_OUT', load_site('v7').node_pose('O_OUT'))" 2>&1 | grep -v 'fleet map arena'
exec ros2 run fleet_gz_sim fleet_view --ros-args -p pose_source:=fleet -p "robots:=[pode2, pode1, pode3]" -p map_file:=v7
