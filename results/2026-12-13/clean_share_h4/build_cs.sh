#!/usr/bin/env bash
# build_cs.sh <sha>: pode-drive 커밋 <sha>의 트리를 ~/gg_build/cs1213/src에 풀고(git archive, 작업 트리 아님)
# clean_tuck_gz2/build_tuck_d.sh와 같은 colcon 인자로 ~/gg_build/cs1213/{build,install}에 빌드한다.
# install/.built_head에 커밋을 적는다(run_cs.sh가 cs_meta.json에 남긴다). 칸 2 잠금 안에서 부른다:
#   HEAVY_SLOT_ONLY=2 bash ~/ros2camp/heavy_slot.sh bash build_cs.sh <sha>
set -eo pipefail
SHA=$1; [ -n "$SHA" ] || { echo "usage: build_cs.sh <sha>"; exit 2; }
B=$HOME/gg_build/cs1213
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
mkdir -p "$B"
rm -rf "$B/src.new"; mkdir -p "$B/src.new"
git -C "$REPO" archive --format=tar "$SHA" | tar -x -C "$B/src.new"
rm -rf "$B/src"; mv "$B/src.new" "$B/src"
FULL=$(git -C "$REPO" rev-parse "$SHA")
set +u
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
cd "$B"
rc=0
rm -f "$B/install/.built_head"  # 빌드가 끝나 성공할 때까지 이 설치본은 어느 커밋도 아니다
nice -n 15 colcon build --base-paths "$B/src" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_follow_wall iponic_bringup --packages-skip-regex 'learning.*' --parallel-workers 2 > "$B/build.log" 2>&1 || rc=$?
tail -3 "$B/build.log"
[ $rc = 0 ] && echo "$FULL" > "$B/install/.built_head"
echo "built $FULL rc=$rc"
exit $rc
