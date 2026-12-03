#!/usr/bin/env bash
# H4 다시 재기(헤드리스): 앞 측정과 같은 구성. v7 seed 1~120, d2 seed 1~20, 끔 / 켬.
#   run_headless.sh [프로세스 수=6]
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
JOBS=${1:-6}
cd "$ROOT" || exit 1
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$ROOT/pc/fleet_core:$ROOT/sim/fake_robots:$PYTHONPATH
git rev-parse HEAD > "$HERE/headless_commit.txt"
for lay in v7 d2; do
  if [ "$lay" = v7 ]; then conds="default no_cleaner"; seeds=$(seq 1 120); else conds="d2_default d2_no_cleaner"; seeds=$(seq 1 20); fi
  for c in off on; do
    v=false; [ "$c" = on ] && v=true
    echo "$c $lay start $(date -Is)"
    nice -n 10 python3 tools/cleaner_defer_sweep.py -c $conds --seeds $seeds --jobs "$JOBS" \
        --set clean_band_from_plan=$v --json "$HERE/${c}_$lay.json" --md "$HERE/${c}_$lay.md" \
        > "$HERE/${c}_$lay.log" 2>&1 || echo "$c $lay FAILED"
  done
done
echo "headless done $(date -Is)"
