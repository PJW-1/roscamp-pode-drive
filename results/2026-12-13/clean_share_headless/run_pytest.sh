#!/usr/bin/env bash
# fleet_core 전체 시험(WSL, 칸 2 잠금 안, nice 19). 결과는 pytest_full.txt.
set -u
OUT=/mnt/c/Users/pjw/ros2camp/wt/cleanshare-1213/results/2026-12-13/clean_share_headless
NEW=/mnt/c/Users/pjw/ros2camp/wt/cleanshare-1213
go() {
  # Windows worktree의 .git은 WSL git이 못 읽으므로 커밋은 부르는 쪽이 HEAD_SHA로 넘긴다
  cd "$NEW/pc/fleet_core" && echo "tree ${HEAD_SHA:-unknown}" && \
    nice -n 19 timeout 3000 python3 -m pytest test -q -p no:cacheprovider 2>&1 | tail -25
  echo "pytest rc=${PIPESTATUS[0]}"
}
export -f go
export OUT NEW HEAD_SHA
HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" bash -c go > "$OUT/pytest_full.txt" 2>&1
tail -4 "$OUT/pytest_full.txt"
