#!/usr/bin/env bash
# 12-03 학원 PC: 새 작업 폴더(wt/fw-c2c4-1203)를 run_1203b.sh가 쓰는 빌드 폴더에 빌드한다(낮은 우선순위). B=<빌드 폴더>로 바꿀 수 있다.
set -eu
W=/home/ane/ros2camp/wt/fw-c2c4-1203
B=${B:-/home/ane/gg_build/fw-c2c4-1203b}
mkdir -p "$B"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
set -u
cd "$B"
git -C "$W" rev-parse HEAD > "$B/built_commit.txt"
nice -n 10 colcon build --base-paths "$W" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim --packages-skip-regex 'learning.*' \
  --parallel-workers 2 > "$B/build.log" 2>&1
tail -5 "$B/build.log"
