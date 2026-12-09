#!/usr/bin/env bash
# 한 커밋의 트리를 WSL ~/gg_build/rs1210/<이름>/src로 옮겨 빌드한다(집 PC, 12-08 full_tests.sh와 같은 방식).
# 사용(WSL 안): build_ws.sh <커밋> <이름> [저장소]
#   저장소 기본 /mnt/c/Users/pjw/ros2camp/pode-drive. git archive로 커밋 트리만 꺼내므로 .git · 작업 트리 변경은 들어가지 않는다.
#   빌드는 colcon build --symlink-install. 설치본은 ~/gg_build/rs1210/<이름>/src/install(판 도구 BUILD_DIR 기본).
#   기록은 ~/gg_build/rs1210/<이름>/out/(env.txt, build.log, summary.txt).
# 끝 코드: 0 빌드 성공, 2 사용법, 3 트리 꺼내기 실패, 4 빌드 실패.
SHA=$1 NAME=$2 REPO=${3:-/mnt/c/Users/pjw/ros2camp/pode-drive}
[ -n "$SHA" ] && [ -n "$NAME" ] || { echo "usage: build_ws.sh <commit> <name> [repo]"; exit 2; }
case $NAME in *[!A-Za-z0-9_.-]*|.*) echo "bad name $NAME"; exit 2 ;; esac
ROOT=${BUILD_ROOT:-$HOME/gg_build/rs1210}
W=$ROOT/$NAME
SRC=$W/src
OUT=$W/out
FULL=$(git -C "$REPO" rev-parse --verify "$SHA^{commit}") || { echo "no commit $SHA in $REPO"; exit 2; }
# 지난 빌드는 지우지 않고 옆으로 옮긴다(WSL 안 rm -rf를 쓰지 않음). 옮긴 폴더는 사람이 정리한다
if [ -e "$W" ]; then
  old=$(mktemp -d "$ROOT/old_${NAME}_XXXX") && mv "$W" "$old/" || { echo "cannot move old $W"; exit 3; }
  echo "old build moved to $old"
fi
mkdir -p "$SRC" "$OUT"
git -C "$REPO" archive --format=tar "$FULL" | tar -x -C "$SRC" || { echo "archive failed"; exit 3; }
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export PYTHONDONTWRITEBYTECODE=1
{ echo "name $NAME sha $FULL repo $REPO"; date -Is; nproc; free -m | head -2; } > "$OUT/env.txt"
cd "$SRC" || exit 3
colcon list --names-only > "$OUT/packages.txt" 2>&1
nice -n 10 colcon build --symlink-install --event-handlers console_direct- > "$OUT/build.log" 2>&1
brc=$?
echo "build rc=$brc sha=$FULL packages=$(wc -l < "$OUT/packages.txt") $(grep -E '^Summary:' "$OUT/build.log" | tail -1)" \
  | tee "$OUT/summary.txt"
date -Is >> "$OUT/env.txt"
[ "$brc" = 0 ] || { echo "BUILD FAILED (see $OUT/build.log)"; exit 4; }
echo "$FULL" > "$W/SHA"
echo "install: $SRC/install"
