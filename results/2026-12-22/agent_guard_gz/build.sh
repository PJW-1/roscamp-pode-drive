#!/usr/bin/env bash
# WSL에서: build.sh <커밋>   그 커밋의 트리를 ~/gg_build/agentguard/src에 풀어 빌드한다(시뮬 소스는 고치지 않는다)
set -eu
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive; DST=$HOME/gg_build/agentguard
sha=$(git -C "$REPO" rev-parse --short=9 "$1")
rm -rf "$DST" && mkdir -p "$DST/src"
git -C "$REPO" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; set -u
MAKEFLAGS=-j2 nice -n 19 colcon build --parallel-workers 2 --event-handlers console_direct- > "$DST/build.log" 2>&1 || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha" > install/.built_head; tail -2 "$DST/build.log"; cat install/.built_head
