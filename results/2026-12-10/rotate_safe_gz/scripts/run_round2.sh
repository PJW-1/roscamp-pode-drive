#!/usr/bin/env bash
# 12-10 2회차 판 전 기준(../criteria_round2.md): GO 앞 제자리 돌기(AIM)를 넣은 코드로 청소 카트 칸
# cartq · cartw · cartn을 차례로 돈다. WSL 안에서: bash run_round2.sh <새 빌드 커밋>
# run_all.sh와 같고, 판 폴더(~/gz_runs/rs1210b)와 칸 목록만 다르다.
# 새 빌드(~/gg_build/rs1210/new)가 그 커밋이 아니면 무거운 작업 잠금 안에서 먼저 빌드한다.
# 칸마다 run_cell.sh(무거운 작업 잠금 · gz.lock · 같은 실패 두 번이면 그 칸 멈춤)를 부른다.
# 칸이 끝났을 때 그 칸의 무효(RTF < 0.9) 판 폴더가 세 개 이상이면 실시간 비가 계속 낮은 것으로 보고 큐를 멈춘다
# (STOP_ALL, 끝 코드 3). 다 돈 큐만 QUEUE_DONE(칸 끝 코드 목록)을 남긴다.
# 기록: ~/gz_runs/rs1210b/run_all.log
set -u
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
SHA=${1:?usage: run_round2.sh <commit>}
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
R=$HOME/gz_runs/rs1210b
export RUNS_DIR=$R  # run_cell.sh도 같은 판 폴더를 쓴다(STOP_ALL · 무효 판을 여기서 센다)
[ -z "${DRY_RUN:-}" ] || { echo "run_round2.sh does not take DRY_RUN (use run_cell.sh with DRY_RUN=1)"; exit 2; }
NEW=$HOME/gg_build/rs1210/new/src/install
LOG=$R/run_all.log
HEAVY=${HEAVY_LOCK:-$HOME/ros2camp/.heavy_run.lock}
mkdir -p "$R"
say() { echo "$(date -Is) $*" | tee -a "$LOG"; }
FULL=$(git -C "$REPO" rev-parse --verify "$SHA^{commit}") || { say "no commit $SHA"; exit 2; }
[ -e "$R/STOP_ALL" ] && { say "STOP_ALL is there from an earlier queue: look at it and remove it first"; exit 2; }
rm -f "$R/QUEUE_DONE"
RCS=""
if [ "$(cat "$HOME/gg_build/rs1210/new/SHA" 2>/dev/null)" != "$FULL" ]; then
  say "build new $FULL (waiting for $HEAVY)"
  flock "$HEAVY" bash "$S/build_ws.sh" "$FULL" new >> "$LOG" 2>&1 || { say "build failed"; exit 4; }
  say "build new done"
fi
FLEET="clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true"
CLEAN_LAUNCH="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true"
CLEAN_FSM="rotate_guard=true ahead_all_legs=true"
cell() {  # <장면> <칸> <N> [환경 변수=값 ...]
  local scene=$1 c=$2 n=$3 rc ninv
  shift 3
  [ -e "$R/STOP_ALL" ] && { say "STOP_ALL found, skip $scene $c"; exit 3; }
  say "cell ${scene}_$c x$n start ($*)"
  env "$@" CODE="$FULL" bash "$S/run_cell.sh" "$scene" "$c" "$n" >> "$LOG" 2>&1
  rc=$?
  ninv=$(find "$R" -maxdepth 1 -name "${scene}_${c}_*.invalid_*" | wc -l)
  say "cell ${scene}_$c end rc=$rc invalid=$ninv"
  RCS="$RCS ${scene}_$c=$rc"
  # 끝 코드 1(설정 · precheck 멈춤) · 2(사용법)는 판을 못 돈 것이다: 큐를 멈춘다
  if [ "$rc" = 1 ] || [ "$rc" = 2 ]; then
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
# 청소 카트 칸 셋(1회차 ① · ⑤와 같은 장면 · 덮어쓰기)
cell cartq new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
cell cartw new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
cell cartn new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
say "queue done:$RCS"
# 칸 끝 코드(0 모두 합격, 3 판정 못 함 · 무효 포함, 4 불합격 판, 1 설정 · precheck 멈춤)를 함께 남긴다
echo "$(date -Is) built $FULL cells:$RCS" > "$R/QUEUE_DONE"
