#!/usr/bin/env bash
# TT-75 v3 Gazebo 판 빌드: 이 worktree를 ~/gg_build/w6-tt75fix에 colcon으로 빌드한다(있으면 바뀐 것만 다시).
# 꾸러미 · 깃발은 12-05 재판 빌드 ~/gg_build/w5_tt75gz와 같다(그때 명령: w5 tt75_build.sh). nice 19.
# 무거운 실행과 겹치지 않게 Gazebo가 도는 동안에는 부르지 않는다.
#   MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix/results/2026-12-06/cleaner_static_v3_gz/scripts/build_v3.sh
source /opt/ros/jazzy/setup.bash
for f in "$HOME/ros2_deps_ws/install/setup.bash" "$HOME/pinky_deps_ws/install/setup.bash"; do
  [ -f "$f" ] && source "$f"
done
SRC=/mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix
B=${BUILD_DIR:-$HOME/gg_build/w6-tt75fix}
mkdir -p "$B" && cd "$B" || exit 1
echo "build start $(date +%T) src $SRC ($(git -C "$SRC" rev-parse --short HEAD 2>/dev/null)) -> $B"
MAKEFLAGS=-j2 nice -n 19 colcon build --parallel-workers 1 --base-paths "$SRC" \
  --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_follow_wall pode_fsm --packages-skip pode_rl_controller pode_compute_bench \
  --packages-skip-regex 'learning.*' 2>&1 | tail -15
rc=${PIPESTATUS[0]}
echo "build end $(date +%T) rc=$rc"
exit "$rc"
