#!/usr/bin/env bash
# WSL에서: build.sh <커밋>   person-dodge worktree의 그 커밋을 풀어 ~/gg_build/person_dodge_1224/src에 빌드한다(run.sh의 SRC 기본값).
# worktree의 git은 Windows git으로만 부른다. 무거운 작업 잠금 둘이 빌 때까지 기다렸다가 쥐고 빌드한다.
# 폴더가 이미 있으면 멈춘다(지우지 않는다). 다른 커밋을 빌드하려면 DST로 새 폴더를 주고, run.sh에는 SRC=$DST/src를 준다
set -e -o pipefail
REV=$1; DST=${DST:-$HOME/gg_build/person_dodge_1224}; CAMP=/mnt/c/Users/pjw/ros2camp
GIT=("/mnt/c/Program Files/Git/cmd/git.exe" -c core.autocrlf=false -C C:/Users/pjw/ros2camp/wt/person-dodge)  # autocrlf를 끄지 않으면 CRLF로 풀린다
[ -n "$REV" ] || { echo "usage: build.sh <commit>"; exit 2; }
[ ! -e "$DST" ] || { echo "$DST already there"; exit 2; }
cd /mnt/c  # git.exe가 WSL 폴더에서 뜨지 않게
sha=$("${GIT[@]}" rev-parse --short=9 "$REV^{commit}")
exec 7>>"$CAMP/.heavy_run.lock" 6>>"$CAMP/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "a Gazebo run is going: not building"; exit 3; fi
[ ! -e "$DST" ] || { echo "$DST already there"; exit 2; }
mkdir -p "$DST/src"
"${GIT[@]}" archive "$sha" | tar -x -C "$DST/src"
cd "$DST/src"
source "$CAMP/wt/w6_env.sh"
nice -n 10 colcon build --event-handlers console_direct- > "$DST/build.log" 2>&1 7>&- 6>&- || { tail -30 "$DST/build.log"; exit 1; }
echo "$sha" > install/.built_head
tail -2 "$DST/build.log"; cat install/.built_head
