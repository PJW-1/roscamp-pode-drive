#!/bin/bash
# tuck_judge.py를 ROS 환경(빌드 BUILD_DIR, 기본 ~/gg_build/tuck1212d/install)에서 돈다
set +u
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
source "${BUILD_DIR:-$HOME/gg_build/tuck1212d/install}/local_setup.bash"
exec python3 "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"/tuck_judge.py "$@"
