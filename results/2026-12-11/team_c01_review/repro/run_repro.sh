#!/bin/bash
# Run repro_traffic.py twice from source (no colcon build needed, fleet_core is pure Python):
#   it1212   = pc/fleet_core of a test/it-1212 checkout (02e6cf69c)
#   baseline = the same fleet_core with calls.py taken from 258400e69^ (only tick_pick differs)
# Usage (WSL): bash run_repro.sh <git checkout of test/it-1212, e.g. ~/gg_build/it1212/src>
# Outputs go next to this script.
source /opt/ros/jazzy/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
repo=${1:?give a git checkout of test/it-1212}
cd "$repo" || exit 9
base=$HOME/gg_build/it1212/baseline_258400e69_parent
rm -rf "$base"; mkdir -p "$base"
cp -r pc/fleet_core "$base/"
git show 258400e69^:pc/fleet_core/fleet_core/traffic/zone/calls.py > "$base/fleet_core/fleet_core/traffic/zone/calls.py" || exit 9
for v in it1212 baseline; do
  if [ $v = it1212 ]; then core=$repo/pc/fleet_core; else core=$base/fleet_core; fi
  f=$here/output_$v.txt
  { git log --format="checkout HEAD %h %s" -1; echo "fleet_core from $core"
    [ $v = baseline ] && echo "calls.py from 258400e69^"; } > "$f"
  # the script finds the team test helpers through its own path: point it at this checkout
  REPRO_REPO=$repo PYTHONPATH=$core:$PYTHONPATH nice -n 10 python3 "$here/repro_traffic.py" all >> "$f" 2>&1
  echo "exit $?" >> "$f"
  echo "== $v"; grep "VERDICT\|Traceback\|exit " "$f"
done
