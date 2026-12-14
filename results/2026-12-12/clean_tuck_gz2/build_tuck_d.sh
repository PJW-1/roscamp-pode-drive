#!/usr/bin/env bash
# build_tuck.sh <sha>: pode-drive 커밋 <sha>의 트리를 ~/gg_build/tuck1212d/src에 풀고(git archive, 작업 트리 아님)
# arc1214 빌드와 같은 colcon 인자로 ~/gg_build/tuck1212d/{build,install}에 빌드한다. 다시 부르면 src를 새 커밋으로 바꿔 다시 빌드한다.
set -eo pipefail
SHA=$1; [ -n "$SHA" ] || { echo "usage: build_tuck.sh <sha>"; exit 2; }
B=$HOME/gg_build/tuck1212d
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
mkdir -p "$B"
rm -rf "$B/src.new"; mkdir -p "$B/src.new"
git -C "$REPO" archive --format=tar "$SHA" | tar -x -C "$B/src.new"
rm -rf "$B/src"; mv "$B/src.new" "$B/src"
git -C "$REPO" rev-parse "$SHA" > "$B/built_commit.txt"
set +u
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
cd "$B"
nice -n 15 colcon build --base-paths "$B/src" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_follow_wall iponic_bringup --packages-skip-regex 'learning.*' --parallel-workers 2 > "$B/build.log" 2>&1
rc=$?
tail -3 "$B/build.log"
echo "built $(cat "$B/built_commit.txt") rc=$rc"
exit $rc
