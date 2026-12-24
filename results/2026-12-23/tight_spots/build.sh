#!/usr/bin/env bash
# WSL에서: build.sh <커밋> [sim.patch]   그 커밋의 트리에 sim.patch(안 주면 지난 비교 판의 것), hand.patch(hand 칸 전용, AGENT_HAND_FILE이 없으면 아무 일도 안 한다),
# escape.patch(agent_escape 인자, 기본 false: rl · choose 칸에서만 켠다)를 얹어
# ~/gg_build/tight에 빌드한다. 무거운 잠금 둘을 쥔다. 판이 도는 동안에는 부르지 않는다. GIT_DIR은 내보내지 않는다
set -e
REV=$1; REPO=/mnt/c/Users/pjw/ros2camp/pode-drive; DST=$HOME/gg_build/tight; CAMP=/mnt/c/Users/pjw/ros2camp
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); OLD=$HERE/../../2026-12-22; SIM=$(readlink -f "${2:-$OLD/agent_gz/sim.patch}"); HAND=$OLD/agent_pick/hand.patch; ESC=$HERE/escape.patch
[ -n "$REV" ] || { echo "usage: build.sh <commit> [sim.patch]"; exit 2; }
exec 7>>"$CAMP/.heavy_run.lock" 6>>"$CAMP/.heavy_run.lock2"
flock -n 7 && flock -n 6 || { echo "another heavy run holds a lock"; exit 3; }
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "a Gazebo run is going: not building"; exit 3; fi
sha=$(git -C "$REPO" rev-parse --short=9 "$REV")
rm -rf "$DST"; mkdir -p "$DST/src"
git -C "$REPO" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
git apply -p1 "$SIM"; git apply -p1 "$HAND"; git apply -p1 "$ESC"
# AI 6판의 소스와 다른 파일(기록용): 후진 규칙 · 고르는 규칙 · hand.patch의 파일뿐이어야 한다
[ ! -d "$HOME/gg_build/agentgz_now/src" ] || diff -rq -x build -x install -x log -x __pycache__ -x '*.pyc' -x results -x docs "$HOME/gg_build/agentgz_now/src" . > "$DST/diff.txt" || true
source "$CAMP/wt/w6_env.sh"
colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 7>&- 6>&- || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha+sim.patch($(sha1sum "$SIM" | cut -c1-10))+hand.patch($(sha1sum "$HAND" | cut -c1-10))+escape.patch($(sha1sum "$ESC" | cut -c1-10))" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head; cat "$DST/diff.txt" 2>/dev/null | cut -c1-200
