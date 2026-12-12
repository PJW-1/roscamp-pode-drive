#!/bin/bash
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
source $HOME/gg_build/rs1210/new1211/src/install/local_setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
SP=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
date +%T; timeout 60 python3 $SP/snap.py ${1:-$SP/../data/snap_$(date +%H%M%S).pkl}
