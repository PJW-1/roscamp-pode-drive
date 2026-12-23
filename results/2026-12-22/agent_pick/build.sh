#!/usr/bin/env bash
# WSL에서: build.sh <커밋>   ../agent_gz/build.sh와 같고, 푸는 곳이 ~/gg_build/agentpick이며 hand.patch(시험 빌드 전용)를 더 얹는다
set -eu
REV=$1
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
DST=$HOME/gg_build/agentpick
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
if pgrep -f "agent_gz/run.sh" > /dev/null; then echo "a run is going: not rebuilding"; exit 3; fi
sha=$(git -C "$REPO" rev-parse --short=9 "$REV")
rm -rf "$DST" && mkdir -p "$DST/src"
git -C "$REPO" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
git apply -p1 "$HERE/../agent_gz/sim.patch"
git apply -p1 "$HERE/hand.patch"
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; set -u
colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha+sim.patch($(sha1sum "$HERE/../agent_gz/sim.patch" | cut -c1-10))+hand.patch($(sha1sum "$HERE/hand.patch" | cut -c1-10))" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head
