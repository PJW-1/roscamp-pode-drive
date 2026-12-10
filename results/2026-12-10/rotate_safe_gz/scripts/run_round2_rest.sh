#!/usr/bin/env bash
# 2회차 큐 이어 돌기: run_round2.sh 부모를 멈춘 뒤(12-10 15:23, 검토 반영 중) 이미 돌던 cartq 칸이 끝나면
# 같은 빌드(4ab701e93)로 cartw · cartn을 돈다. 칸 처리 규칙은 run_round2.sh와 같다(끝 코드 1 · 2 · STOP_ALL · 무효 3개면 멈춤).
# WSL 안에서: setsid nohup bash run_round2_rest.sh <기다릴 run_cell PID> &
set -u
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
WAIT_PID=${1:?usage: run_round2_rest.sh <run_cell pid of cartq>}
R=$HOME/gz_runs/rs1210b
export RUNS_DIR=$R
NEW=$HOME/gg_build/rs1210/new/src/install
LOG=$R/run_all.log
WANT=4ab701e9333f819756a9abdfe1f0769d931eef35
say() { echo "$(date -Is) $*" | tee -a "$LOG"; }
while kill -0 "$WAIT_PID" 2>/dev/null; do sleep 20; done
say "cartq run_cell $WAIT_PID ended; go on with cartw and cartn"
[ "$(cat "$HOME/gg_build/rs1210/new/SHA" 2>/dev/null)" = "$WANT" ] || { say "new build is not $WANT: stop"; exit 2; }
FLEET="clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true"
CLEAN_LAUNCH="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true"
CLEAN_FSM="rotate_guard=true ahead_all_legs=true"
RCS=""
cell() {
  local scene=$1 c=$2 n=$3 rc ninv
  shift 3
  [ -e "$R/STOP_ALL" ] && { say "STOP_ALL found, skip $scene $c"; exit 3; }
  say "cell ${scene}_$c x$n start ($*)"
  env "$@" CODE="$WANT" bash "$S/run_cell.sh" "$scene" "$c" "$n" >> "$LOG" 2>&1
  rc=$?
  ninv=$(find "$R" -maxdepth 1 -name "${scene}_${c}_*.invalid_*" | wc -l)
  say "cell ${scene}_$c end rc=$rc invalid=$ninv"
  RCS="$RCS ${scene}_$c=$rc"
  if [ "$rc" != 0 ] && [ "$rc" != 3 ] && [ "$rc" != 4 ]; then
    say "cell ${scene}_$c could not run (rc=$rc): stop the queue"
    echo "setup rc=$rc in ${scene}_$c" >> "$R/STOP_ALL"
    exit 3
  fi
  [ -e "$R/STOP_ALL" ] && { say "STOP_ALL written during ${scene}_$c: stop the queue"; exit 3; }
  if [ "$ninv" -ge 3 ]; then
    say "real-time factor stays low (3 invalid runs in ${scene}_$c): stop the queue"
    echo "rtf low in ${scene}_$c" > "$R/STOP_ALL"
    exit 3
  fi
}
cell cartw new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
cell cartn new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
say "queue done (cartq rc is in its own lines above):$RCS"
echo "$(date -Is) built $WANT cells:$RCS (cartq ran from run_round2.sh)" > "$R/QUEUE_DONE"
