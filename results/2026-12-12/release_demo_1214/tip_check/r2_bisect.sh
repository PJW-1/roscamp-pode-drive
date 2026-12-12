#!/usr/bin/env bash
# Run the new 1214b R2 failures against the Python sources of each release-chain commit.
# Uses the 7a7a03f93 install for messages and C++ only; Python packages come from each commit's source.
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
INST=$HOME/gg_build/r1214/release/src/install
W=$HOME/gg_build/r2_bisect
OUT=$W/out.txt
mkdir -p "$W"; : > "$OUT"
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source "$INST/setup.bash"
export ROS_DOMAIN_ID=41 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
for c in "$@"; do
  T=$W/$c
  if [ ! -d "$T" ]; then
    mkdir -p "$T"
    git -C "$REPO" archive "$c" pc sim pode interfaces | tar -x -C "$T" || { echo "$c archive failed" >> "$OUT"; continue; }
  fi
  pp=$(find "$T/pc" "$T/sim" "$T/pode" -maxdepth 2 -name setup.py -printf '%h:' 2>/dev/null)
  r1=$(cd "$T/sim/fake_robots" && PYTHONPATH="$pp$PYTHONPATH" timeout 900 nice -n 10 python3 -m pytest -q -p no:cacheprovider test/test_world_cleaner.py 2>&1 | tail -1)
  r2=$(cd "$T/pc/fleet_core" && PYTHONPATH="$pp$PYTHONPATH" timeout 600 nice -n 10 python3 -m pytest -q -p no:cacheprovider "test/test_coverage_edge.py" -k before_the_corner_arc 2>&1 | tail -1)
  r3=$(cd "$T/pode/pode_fsm" && PYTHONPATH="$pp$PYTHONPATH" timeout 900 nice -n 10 python3 -m pytest -q -p no:cacheprovider "test/test_ros_no_motion.py::test_zone_goals_give_the_same_sequences_as_fake_pode" 2>&1 | tail -1)
  printf '%s | world_cleaner: %s | coverage_edge: %s | no_motion: %s\n' "$c" "$r1" "$r2" "$r3" | tee -a "$OUT"
done
echo done >> "$OUT"
