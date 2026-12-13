#!/usr/bin/env bash
# 실물 실행기 시험(test_fleet.sh · test_robots.sh)을 WSL 따로 clone에서 돈다. worktree의 .git 파일은 Windows 경로라
# WSL git이 읽지 못하고, GIT_DIR/GIT_WORK_TREE를 준 채 돌리면 시험 안의 git init이 공유 설정을 건드린다(12-13 16:21 사고).
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <커밋>
REL=$1; [ -n "$REL" ] || { echo "usage: tf_check.sh <commit>"; exit 1; }
D=$HOME/gg_build/r1214/tf_check
rm -rf "$D"; git clone -q --shared --no-checkout /mnt/c/Users/pjw/ros2camp/pode-drive/.git "$D" || exit 1
git -C "$D" -c core.autocrlf=false checkout -q --detach "$REL" || exit 1
unset GIT_DIR GIT_WORK_TREE
cd "$D" || exit 1
echo "commit $(git rev-parse --short HEAD)"
bash tools/real_pode/transport_cleaner/test_fleet.sh > "$D.fleet.out" 2>&1; echo "test_fleet rc=$? $(tail -1 "$D.fleet.out")"
bash tools/real_pode/transport_cleaner/test_robots.sh > "$D.robots.out" 2>&1; echo "test_robots rc=$? $(tail -1 "$D.robots.out")"
grep -E "^실패|FAIL" "$D.fleet.out" "$D.robots.out" | head -10
