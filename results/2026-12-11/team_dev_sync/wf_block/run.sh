#!/usr/bin/env bash
TREE="$1"; shift
SCRIPT="$1"; shift
cd "$HOME/gg_build/s1211/$TREE/src/sim/fake_robots"
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
source "$HOME/gg_build/s1211/$TREE/src/install/local_setup.bash" >/dev/null 2>&1
export ROS_DOMAIN_ID=43 PYTHONDONTWRITEBYTECODE=1
nice -n 19 taskset -c 0-3 timeout 900 python3 "/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/wfb/$SCRIPT" "$TREE" "$@" 2>&1 | grep -v "^fleet map"
