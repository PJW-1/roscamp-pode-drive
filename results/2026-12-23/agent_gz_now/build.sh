#!/usr/bin/env bash
# WSL에서: build.sh <커밋>   그 커밋의 트리에 지난 비교 판과 같은 sim.patch를 얹어 ~/gg_build/agentgz_now에 빌드한다(지난 판의 agent_gz/build.sh와 같은 일, 자리만 다르다).
# 무거운 잠금 둘이 빌 때까지 기다렸다가 쥐고 빌드한다. GIT_DIR은 내보내지 않는다
set -e
REV=$1; REPO=/mnt/c/Users/pjw/ros2camp/pode-drive; DST=$HOME/gg_build/agentgz_now; CAMP=/mnt/c/Users/pjw/ros2camp
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); SIM=$HERE/../../2026-12-22/agent_gz/sim.patch
[ -n "$REV" ] || { echo "usage: build.sh <commit>"; exit 2; }
exec 7>>"$CAMP/.heavy_run.lock" 6>>"$CAMP/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "a Gazebo run is going: not building"; exit 3; fi
sha=$(git -C "$REPO" rev-parse --short=9 "$REV")
rm -rf "$DST"; mkdir -p "$DST/src"
git -C "$REPO" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
git apply -p1 "$SIM"
diff -rq -x build -x install -x log -x __pycache__ -x '*.pyc' -x results -x docs "$HOME/gg_build/agentgz/src" . > "$DST/diff.txt" || true  # 지난 판의 소스와 다른 파일(기록용)
source "$CAMP/wt/w6_env.sh"
colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 7>&- 6>&- || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha+sim.patch($(sha1sum "$SIM" | cut -c1-10))" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head
