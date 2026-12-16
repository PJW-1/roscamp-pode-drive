#!/usr/bin/env bash
# Build a commit in a clean WSL clone and run the package suites that the ZoneWorld commits touch.
#   bash zw_main.sh <commit> <work dir name>
C=$1 NAME=$2
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
W=$HOME/gg_build/$NAME
OUT=$W.out
: > "$OUT"
say() { echo "$(date '+%F %T') $*" | tee -a "$OUT"; }
rm -rf "$W"
git clone -q --shared --no-checkout "$REPO" "$W" && git -C "$W" checkout -q --detach "$C" || { say "clone failed"; exit 1; }
say "tree $(git -C "$W" rev-parse HEAD)"
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
cd "$W" || exit 1
nice -n 10 colcon build --event-handlers console_direct- > "$W.build.log" 2>&1; brc=$?
say "build rc=$brc $(grep -E '^Summary:' "$W.build.log" | tail -1)"
[ "$brc" = 0 ] || exit 2
git rev-parse HEAD > install/.built_head
source install/setup.bash
export ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
for p in sim/fake_robots pode/pode_fsm sim/fleet_gz_sim; do
  lk=/dev/null
  [ "$p" = sim/fleet_gz_sim ] && lk=$HOME/.s1211_pinned.lock
  r=$(cd "$W/$p" && flock "$lk" timeout 3600 nice -n 10 python3 -m pytest -q -p no:cacheprovider test 2>&1 | tee "$W.$(basename "$p").log" | grep -E "passed|failed|error" | tail -1)
  say "$p: $r"
done
say done
