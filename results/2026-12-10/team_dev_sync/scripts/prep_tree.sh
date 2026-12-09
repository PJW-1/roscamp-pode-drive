#!/usr/bin/env bash
# 시험 사본: 개인 레포 저장소에서 git clone --shared 뒤 그 커밋을 꺼낸다(WSL git, LF, .git 있음).
# 사용: prep_tree.sh <main|team|merged> <커밋>
NAME=$1 SHA=$2
case $NAME in main|team|merged) ;; *) echo "bad name $NAME"; exit 2 ;; esac
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive/.git
SRC=$HOME/gg_build/s1210/$NAME/src
case $SRC in "$HOME"/gg_build/s1210/*/src) rm -rf "$SRC" ;; *) exit 2 ;; esac
mkdir -p "$(dirname "$SRC")"
git clone -q --shared --no-checkout "$REPO" "$SRC" || exit 3
git -C "$SRC" -c core.autocrlf=false checkout -q --detach "$SHA" || exit 4
echo "$NAME $(git -C "$SRC" rev-parse HEAD) $(git -C "$SRC" ls-files | wc -l) files"
