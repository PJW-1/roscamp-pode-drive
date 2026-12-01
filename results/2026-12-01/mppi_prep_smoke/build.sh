#!/bin/bash
# Build the packages the real Nav2 launch needs into ~/gg_build/mppi_prep
SRC=/mnt/c/Users/pjw/ros2camp/pd-mppi-prep
OUT=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/n26/smoke
B=$HOME/gg_build/mppi_prep
mkdir -p "$B"
source /opt/ros/jazzy/setup.bash
cd "$B"
export MAKEFLAGS=-j2
echo "git: $(git -C $SRC log -1 --oneline)"
nice -n 19 colcon --log-base "$B/log" build \
  --base-paths $SRC/pode/pode_nav_config $SRC/pode/pode_timing_shim $SRC/interfaces/fleet_interfaces \
    $SRC/pode/pode_avoidance $SRC/pode/pode_plan_keep $SRC/pode/pode_peer_obstacles \
    $SRC/pode/pode_scan_filter \
  --build-base "$B/build" --install-base "$B/install" \
  --parallel-workers 1 --event-handlers console_direct- 2>&1 | tail -40
echo "colcon exit: ${PIPESTATUS[0]}"
