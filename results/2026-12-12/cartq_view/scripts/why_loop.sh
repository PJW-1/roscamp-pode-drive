#!/bin/bash
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
source $HOME/gg_build/rs1210/new1211/src/install/local_setup.bash
SP=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
python3 $SP/why_loop.py $SP/../data/map_v7_pode3.pkl "$@"
