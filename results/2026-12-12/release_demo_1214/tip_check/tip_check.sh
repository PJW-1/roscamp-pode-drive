#!/usr/bin/env bash
# README 0.11 checks 2-4 on the new release tip, in a clean WSL clone, with the R1 build's install for messages and nodes.
TIP=$1
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
INST=$HOME/gg_build/r1214/release/src/install
C=$HOME/gg_build/r1214b_tip
OUT=$C.out
: > "$OUT"
rm -rf "$C"
git clone -q --shared --no-checkout "$REPO" "$C" && git -C "$C" checkout -q --detach "$TIP" || { echo "clone failed" | tee -a "$OUT"; exit 1; }
echo "tip $(git -C "$C" rev-parse HEAD)" | tee -a "$OUT"
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
source "$INST/setup.bash"
export ROS_DOMAIN_ID=39 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
r=$(cd "$C/tools" && flock "$HOME/.s1211_pinned.lock" timeout 3600 nice -n 10 python3 -m pytest -q -p no:cacheprovider test/test_real_pode.py 2>&1 | grep -E "passed|failed|error" | tail -1)
echo "check2 test_real_pode: $r" | tee -a "$OUT"
r=$(cd "$C/tools/real_pode/transport_cleaner" && BASE_REV=a3b81e005 timeout 1800 nice -n 10 bash test_robots.sh 2>&1 | tail -1)
echo "check3 test_robots: $r" | tee -a "$OUT"
r=$(cd "$C/pc/fleet_core" && timeout 900 nice -n 10 python3 -m pytest -q -p no:cacheprovider test/test_coverage_edge.py 2>&1 | grep -E "passed|failed|error" | tail -1)
echo "check4 test_coverage_edge: $r" | tee -a "$OUT"
echo done >> "$OUT"
