#!/usr/bin/env bash
# 12-10 fw-gap4 빌드: 작업 트리 W를 B에 빌드한다(무거운 작업 잠금 안에서). chain_gap4.sh가 $B/build.sh로 부른다
set -eu
W=${W:-$HOME/ros2camp/wt/fw-gap4-1210}
B=${B:-$HOME/gg_build/fw-gap4-1210}
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
set -u
cd "$B"
git -C "$W" rev-parse HEAD > "$B/built_commit.txt"
git -C "$W" status --porcelain > "$B/built_dirty.txt"
nice -n 5 colcon build --base-paths "$W" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_follow_wall iponic_bringup --packages-skip-regex 'learning.*' \
  --parallel-workers 3 > "$B/build.log" 2>&1
tail -5 "$B/build.log"
