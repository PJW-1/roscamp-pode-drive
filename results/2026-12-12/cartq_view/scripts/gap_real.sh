#!/bin/bash
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
source $HOME/gg_build/rs1210/new1211/src/install/local_setup.bash
python3 "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"/gap_real.py "$@"
