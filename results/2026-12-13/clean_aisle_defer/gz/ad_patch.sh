#!/bin/bash
# 빌드 소스(~/gg_build/rs1210/aisle1213/src, 관제 코드 커밋으로 빌드)에 그 뒤 커밋 $1의 판 도구 파일만 옮긴다.
# results/2026-12-13/clean_aisle_defer/ 밖이 바뀌었으면 멈춘다(관제 코드가 바뀌면 다시 빌드한다)
set -u
TO=${1:?commit}
W=$HOME/gg_build/rs1210/aisle1213; S=$W/src; G=/mnt/c/Users/pjw/ros2camp/pode-drive
TO=$(git -C $G rev-parse --verify "$TO^{commit}") || exit 2
BUILT=$(cat $W/SHA) || exit 2
git -C $G merge-base --is-ancestor "$BUILT" "$TO" || { echo "$TO does not contain $BUILT"; exit 2; }
files=$(git -C $G diff --name-only "$BUILT" "$TO")
for f in $files; do
  case $f in results/2026-12-13/clean_aisle_defer/*) ;; *) echo "file outside the kit: $f (stop: rebuild)"; exit 2 ;; esac
done
for f in $files; do
  mkdir -p "$(dirname "$S/$f")"
  git -C $G show "$TO:$f" > "$S/$f" || { echo "cannot write $f"; exit 3; }
  git -C $G show "$TO:$f" | cmp -s - "$S/$f" || { echo "differs after copy: $f"; exit 3; }
done
echo "$TO" > $W/PATCHED_TO
echo "patched $(echo $files | wc -w) files to $TO: $files"
