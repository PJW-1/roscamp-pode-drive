#!/usr/bin/env bash
# clean_share 헤드리스 교통 시험(판 전 기준: ../../../docs/clean_share_design_2026-12-13.md 6절).
# 칸 2(빌드 · 헤드리스) 잠금 안에서 nice 19로 돈다. 1) 스위치 넣기 전 트리(d71384f17)의 꺼짐 지문,
# 2) 이 브랜치 꺼짐 지문 비교(다르면 1), 3) 같은 seed로 꺼짐 · 켬.
set -u
OUT=/mnt/c/Users/pjw/ros2camp/wt/cleanshare-1213/results/2026-12-13/clean_share_headless
BASE=/mnt/c/Users/pjw/ros2camp/wt/cs-base
NEW=/mnt/c/Users/pjw/ros2camp/wt/cleanshare-1213
SEEDS="$(seq -s ' ' 1 40)"
JOBS=${JOBS:-3}
REDO_BASE=${REDO_BASE:-0}
run() {
  date '+%F %T start'
  if [ -s "$OUT/base_off.json" ] && [ "${REDO_BASE:-0}" != 1 ]; then
    echo "base_off kept (REDO_BASE=1 to run again)"  # 기준 트리는 바뀌지 않는다
  else
    cd "$BASE" && nice -n 19 python3 tools/clean_share_sweep.py --compare-baseline --seeds $SEEDS --jobs "$JOBS" \
      --json "$OUT/base_off.json" > "$OUT/base_off.txt" 2>&1; echo "base_off rc=$?"
  fi
  cd "$NEW" && nice -n 19 python3 tools/clean_share_sweep.py --compare-baseline --seeds $SEEDS --jobs "$JOBS" \
    --baseline "$OUT/base_off.json" --json "$OUT/new_off.json" > "$OUT/new_off.txt" 2>&1; echo "new_off rc=$?"
  cd "$NEW" && nice -n 19 python3 tools/clean_share_sweep.py -c off on --on clean_share=true --seeds $SEEDS \
    --jobs "$JOBS" --json "$OUT/onoff.json" --md "$OUT/onoff.md" > "$OUT/onoff.txt" 2>&1; echo "onoff rc=$?"
  date '+%F %T end'
}
export -f run
export OUT BASE NEW SEEDS JOBS REDO_BASE
HEAVY_SLOT_ONLY=2 bash "$HOME/ros2camp/heavy_slot.sh" bash -c run > "$OUT/sweep.log" 2>&1
tail -5 "$OUT/sweep.log"
