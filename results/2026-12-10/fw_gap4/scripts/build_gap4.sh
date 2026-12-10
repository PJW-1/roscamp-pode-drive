#!/usr/bin/env bash
# 12-10 fw-gap4 빌드: 작업 트리 W를 B에 빌드한다(무거운 작업 잠금 안에서). chain_gap4.sh가 $B/build.sh로 부른다
set -eu
W=${W:-$HOME/ros2camp/wt/fw-gap4-1210}
B=${B:-$HOME/gg_build/fw-gap4-1210}
# 빌드 기록은 빌드가 성공한 뒤에만 남긴다(실패 · 중단이면 옛 설치물이 HEAD 검사를 통과하지 않게 먼저 지운다)
rm -f "$B/built_commit.txt" "$B/built_dirty.txt"
# 학원 PC · 집 PC의 겹쳐 쓰는 설치와 윈도 작업 트리의 git(env_gap4.sh)
source "$(dirname "$(readlink -f "$0")")/env_gap4.sh"
set +u
source_deps || { echo "cannot source the ROS environment"; exit 1; }
set -u
cd "$B"
rgit "$W" rev-parse HEAD > "$B/built_commit.tmp"
rgit "$W" status --porcelain > "$B/built_dirty.tmp"
if ! nice -n 5 colcon build --base-paths "$W" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_follow_wall iponic_bringup --packages-skip-regex 'learning.*' \
  --parallel-workers 3 > "$B/build.log" 2>&1; then
  tail -5 "$B/build.log"
  rm -f "$B/built_commit.tmp" "$B/built_dirty.tmp"
  echo "build failed; no build record"
  exit 1
fi
mv "$B/built_dirty.tmp" "$B/built_dirty.txt"
mv "$B/built_commit.tmp" "$B/built_commit.txt"
tail -5 "$B/build.log"
