#!/bin/bash
# 사용자 12-12 20:10 지시: cartq 옛 길 확인 3판(잠금 4번). 낮 다시 보기(view_cartq.sh)와 같은 조건 + cleaner_plan_keep:=false.
# 판마다 RUNS_DIR을 따로 쓰고 run_cell.sh cartq new 1을 돈다(낮 view_cartq_loop.sh와 같은 꼴: 판 이름 cartq_new_1).
# 칸 1(~/ros2camp/.heavy_run.lock)은 부모(HEAVY_SLOT_ONLY=1 heavy_slot.sh)가 세 판 내내 쥔다. 그래서 안쪽 잡기는 HEAVY_LOCK= 로 끈다.
# 판마다 끝나면 cartq_judge.py로 판정한다. 두 판이 같은 항목을 못 채우면 남은 판은 돌지 않는다(README 1.5절).
# 사용: HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh bash run_cartq_nokeep.sh [--dry-run]
HERE=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
S=$(readlink -f "$HERE/../../../2026-12-10/rotate_safe_gz/scripts")
B=$HOME/gg_build/rs1210/cartq1212
export RS_PLACED=first_model DOMAIN=74
export BUILD_DIR=$B/src/install CODE=$(cat "$B/SHA")
export FLEET_PARAM_OVERRIDES="clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true"
export GZ_LAUNCH_EXTRA="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true gui:=true rviz:=pode3 cleaner_plan_keep:=false"
export PODE_FSM_OVERRIDES="rotate_guard=true ahead_all_legs=true rotate_guard_swept=true rotate_guard_fix_memory=true"
export HEAVY_LOCK=
LOG=$HOME/gz_runs/cqk1212.log
echo "$(date '+%F %T') cartq nokeep start pid $$ build $CODE scripts $S" | tee -a "$LOG"
if [ "${1:-}" = --dry-run ]; then
  export RUNS_DIR=$HOME/gz_runs/cqk1212_dry DRY_RUN=1; mkdir -p "$RUNS_DIR"
  exec bash "$S/run_cell.sh" cartq new 1
fi
set +u
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1
done_runs=()
declare -A failed
for i in 1 2 3; do
  export RUNS_DIR=$HOME/gz_runs/cqk1212_$i
  mkdir -p "$RUNS_DIR"
  echo "$(date '+%F %T') run $i start ($RUNS_DIR)" | tee -a "$LOG"
  bash "$S/run_cell.sh" cartq new 1; rc=$?
  echo "$(date '+%F %T') run $i run_cell rc=$rc" | tee -a "$LOG"
  R=$RUNS_DIR/cartq_new_1
  [ -e "$R/DONE" ] || { echo "$(date '+%F %T') run $i: no DONE run folder, stop" | tee -a "$LOG"; break; }
  done_runs+=("$R")
  ( source "$BUILD_DIR/local_setup.bash"; python3 "$HERE/cartq_judge.py" "$R" --json "$RUNS_DIR/cartq_judge.jsonl" ) > "$RUNS_DIR/cartq_judge.txt" 2>> "$RUNS_DIR/cartq_judge.err"
  tail -1 "$RUNS_DIR/cartq_judge.txt" | tee -a "$LOG"
  for c in c1_kept_0 c2_gap_over_0 c3_loop_0 c4_home; do
    if grep -q "\"$c\": false" "$RUNS_DIR/cartq_judge.jsonl"; then failed[$c]=$(( ${failed[$c]:-0} + 1 )); fi
  done
  stop=
  for c in "${!failed[@]}"; do [ "${failed[$c]}" -ge 2 ] && stop="$stop $c"; done
  [ -n "$stop" ] && { echo "$(date '+%F %T') same item failed in two runs:$stop -> stop" | tee -a "$LOG"; break; }
done
( source "$BUILD_DIR/local_setup.bash"; python3 "$HERE/cartq_judge.py" "${done_runs[@]}" --json "$HOME/gz_runs/cqk1212_all.jsonl" ) > "$HOME/gz_runs/cqk1212_all.txt" 2>> "$HOME/gz_runs/cqk1212_all.err"
tail -1 "$HOME/gz_runs/cqk1212_all.txt" | tee -a "$LOG"
echo "$(date '+%F %T') cartq nokeep end" | tee -a "$LOG"
