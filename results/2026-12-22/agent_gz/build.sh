#!/usr/bin/env bash
# WSL에서: build.sh <커밋>   그 커밋의 트리를 ~/gg_build/agentgz/src에 풀고 sim.patch(시뮬 연결 · 바퀴 막기 대역 고리)를 얹어 빌드한다.
# 저장소 소스는 고치지 않는다. 읽기만 하는 git archive를 쓰고 GIT_DIR은 내보내지 않는다. 판이 도는 동안에는 부르지 않는다
set -eu
REV=$1
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
DST=$HOME/gg_build/agentgz
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
if pgrep -f "agent_gz/run.sh" > /dev/null; then echo "a run is going: not rebuilding"; exit 3; fi
sha=$(git -C "$REPO" rev-parse --short=9 "$REV")
rm -rf "$DST" && mkdir -p "$DST/src"
git -C "$REPO" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
git apply -p1 "$HERE/sim.patch"
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; set -u
colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha+sim.patch($(sha1sum "$HERE/sim.patch" | cut -c1-10))" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head
