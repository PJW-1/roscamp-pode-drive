#!/bin/bash
source /opt/ros/jazzy/setup.bash
cd /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r5
nice -n 19 python3 -s bag.py "$@"
