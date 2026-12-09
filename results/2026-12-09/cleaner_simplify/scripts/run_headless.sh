#!/usr/bin/env bash
# 헤드리스 판(기준: docs/cleaner_simplify_criteria_2026-12-09.md 1절). 저장소 뿌리에서 돈다.
#   bash results/2026-12-09/cleaner_simplify/scripts/run_headless.sh [jobs]
set -eo pipefail
JOBS="${1:-4}"
ROOT="$(git rev-parse --show-toplevel)"
OUT="$ROOT/results/2026-12-09/cleaner_simplify"
S="$OUT/scripts"
set +u
source /opt/ros/jazzy/setup.bash
source /home/ane/ros2camp/academy_1207_pm/simenv.sh 62
set -u
cd "$ROOT"
echo "code $(git rev-parse --short HEAD), jobs $JOBS, $(date '+%F %T')" | tee "$OUT/run.log"
sweep() {  # 칸 이름, seed 범위, 더할 파라미터...
  local name="$1" seeds="$2"; shift 2
  local sets=()
  for kv in "$@"; do sets+=(--set "$kv"); done
  echo "== $name seeds $seeds $* $(date +%T)" | tee -a "$OUT/run.log"
  python3 tools/cleaner_defer_sweep.py -c default d2_default --seeds $(seq $seeds) --jobs "$JOBS" \
    "${sets[@]}" --json "$OUT/$name.json" --md "$OUT/$name.md" >/dev/null
}
sweep main "1 40"
sweep keep "1 40" clean_keep_line=true
sweep box "1 20" clean_box_skip=true
echo "== 판정 $(date +%T)" | tee -a "$OUT/run.log"
set +e
python3 "$S/headless_judge.py" keep "$OUT/main.json" "$OUT/keep.json" --md "$OUT/judge_keep.md" >/dev/null
echo "H-A rc=$?" | tee -a "$OUT/run.log"
python3 "$S/headless_judge.py" box "$OUT/main.json" "$OUT/box.json" --md "$OUT/judge_box.md" >/dev/null
echo "H-B rc=$?" | tee -a "$OUT/run.log"
