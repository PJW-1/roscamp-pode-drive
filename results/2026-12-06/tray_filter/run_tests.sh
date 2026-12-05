#!/usr/bin/env bash
# WSL에서 관련 패키지를 자기 빌드 폴더에 빌드하고 시험한다.
# 사용: MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/w6-trayfilter/results/2026-12-06/tray_filter/run_tests.sh
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-trayfilter
B=$HOME/gg_build/w6-trayfilter
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export ROS_DOMAIN_ID=71
cd "$WT" || exit 1
colcon build --base-paths pode/pode_scan_filter pode/pode_nav_config pode/pode_avoidance \
  pode/pode_plan_keep pode/pode_peer_obstacles pode/pode_timing_shim interfaces/fleet_interfaces \
  --build-base "$B/build" --install-base "$B/install" 2>&1 | tail -5
source "$B/install/setup.bash"
python3 -m pytest pode/pode_scan_filter/test -q 2>&1 | tail -4
python3 -m pytest pode/pode_nav_config/test -q 2>&1 | tail -8
python3 -m pytest tools/test/test_tray_scan_probe.py tools/test/test_real_pode_tray.py \
  tools/test/test_real_pode.py -q 2>&1 | tail -8
