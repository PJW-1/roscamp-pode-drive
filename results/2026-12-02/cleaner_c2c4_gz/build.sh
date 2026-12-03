#!/usr/bin/env bash
# fw-c2c4 작업 폴더를 ~/gg_build/fw-c2c4에 빌드한다(이 PC 환경 체인, 낮은 우선순위).
set -eu
W=/home/ane/ros2camp/wt/fw-c2c4
B=/home/ane/gg_build/fw-c2c4
mkdir -p "$B"
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
cd "$B"
nice -n 5 colcon build --base-paths "$W" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim --packages-skip-regex 'learning.*' \
  --parallel-workers 2 > "$B/build.log" 2>&1
tail -5 "$B/build.log"
