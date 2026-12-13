#!/bin/bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
S=$1; mode=$2
trap 'exit 130' INT TERM
if [ "$mode" = fix ]; then
  ( env --default-signal=INT ros2 bag record -s mcap -o "$S/bag_$mode" -e '^/sigtest' > "$S/bag_$mode.out" 2>&1 ) &
else
  ( ros2 bag record -s mcap -o "$S/bag_$mode" -e '^/sigtest' > "$S/bag_$mode.out" 2>&1 ) &
fi
sleep 6
p=$(pgrep -f "bag record -s mcap -o $S/bag_$mode")
echo "$mode recorder $(grep SigIgn /proc/$p/status) shell $(grep SigIgn /proc/$$/status)"
kill -INT $p
for i in $(seq 15); do kill -0 $p 2>/dev/null || break; sleep 1; done
kill -0 $p 2>/dev/null && { echo "$mode: still alive after INT+15s, killing"; kill -9 $p; } || echo "$mode: exited after ${i}s"
ls $S/bag_$mode
