#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/gg_build/w5_tt75gz/install/setup.bash
nice -n 10 python3 /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w5/g6/gap_when.py "$@"
