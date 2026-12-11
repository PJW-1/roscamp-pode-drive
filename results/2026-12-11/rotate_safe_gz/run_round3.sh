#!/usr/bin/env bash
# 12-11 3회차 판 전 기준(criteria_round3.md): 옮기는 길을 꺾는 점마다 끊고(제자리 돌기 → 곧은 조각), 옮기기를
# 다리마다 종류와 상관없이 3번까지로 묶은 코드로 청소 카트 칸 cartq · cartw · cartn을 차례로 돈다.
# WSL 안에서: bash run_round3.sh <새 빌드 커밋>
# 12-10 run_round2.sh와 같고, 다른 것은 판 폴더(~/gz_runs/rs1211), 빌드 이름(new1211), 카트 놓인 시각 규칙
# (RS_PLACED=first_model: 놓기 시도 뒤 첫 모델 기록)이다. 판 도구는 ../../2026-12-10/rotate_safe_gz/scripts를 쓴다
# (bag에 rotate_guard/path · local_costmap/costmap · global_costmap/costmap이 들어간다, run_cell.sh).
# 운반 칸(tfix · tnav)은 사용자 결정 전에는 돌지 않는다(이 큐에 없다).
# 새 빌드(~/gg_build/rs1210/new1211)가 그 커밋이 아니면 무거운 작업 잠금(flock ~/ros2camp/.heavy_run.lock) 안에서
# 먼저 빌드한다. 칸마다 run_cell.sh(무거운 작업 잠금 · gz.lock · 같은 실패 두 번이면 그 칸 멈춤)를 부른다.
# 칸이 끝났을 때 그 칸의 무효(RTF < 0.9) 판 폴더가 세 개 이상이면 큐를 멈춘다(STOP_ALL, 끝 코드 3).
# 다 돈 큐만 QUEUE_DONE(칸 끝 코드 목록)을 남긴다. 기록: ~/gz_runs/rs1211/run_all.log
set -u
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../2026-12-10/rotate_safe_gz/scripts" && pwd)
SHA=${1:?usage: run_round3.sh <commit>}
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive
R=$HOME/gz_runs/rs1211
export RUNS_DIR=$R  # run_cell.sh도 같은 판 폴더를 쓴다(STOP_ALL · 무효 판을 여기서 센다)
export RS_PLACED=first_model  # rs_judge.py(--check · --early · 판정 모두): 카트 놓인 시각 = 놓기 시도 뒤 첫 모델 기록
[ -z "${DRY_RUN:-}" ] || { echo "run_round3.sh does not take DRY_RUN (use run_cell.sh with DRY_RUN=1)"; exit 2; }
NAME=new1211
NEW=$HOME/gg_build/rs1210/$NAME/src/install
LOG=$R/run_all.log
HEAVY=${HEAVY_LOCK:-$HOME/ros2camp/.heavy_run.lock}
mkdir -p "$R"
say() { echo "$(date -Is) $*" | tee -a "$LOG"; }
FULL=$(git -C "$REPO" rev-parse --verify "$SHA^{commit}") || { say "no commit $SHA"; exit 2; }
[ -e "$R/STOP_ALL" ] && { say "STOP_ALL is there from an earlier queue: look at it and remove it first"; exit 2; }
rm -f "$R/QUEUE_DONE"
RCS=""
if [ "$(cat "$HOME/gg_build/rs1210/$NAME/SHA" 2>/dev/null)" != "$FULL" ]; then
  say "build $NAME $FULL (waiting for $HEAVY)"
  flock "$HEAVY" bash "$S/build_ws.sh" "$FULL" "$NAME" >> "$LOG" 2>&1 || { say "build failed"; exit 4; }
  say "build $NAME done"
fi
# 12-12 02:40 사용자 결정: 같은 청소 다리에서 쓸기 검사 BLOCKED가 3번 이어지면 건너뛰기(clean_swept_skip_after)는
# 기본 끔이고 이 칸에서만 3으로 켠다. 판은 월요일 전에 돌지 않는다
FLEET="clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true clean_swept_skip_after=3"
CLEAN_LAUNCH="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true"
# 12-11 19시 사용자 결정: 직사각형 몸 쓸기 검사(rotate_guard_swept)와 실패한 옮기기 기억(rotate_guard_fix_memory)은
# 기본 끔이고 이 칸에서만 켠다(criteria_round3.md 2절 5 · 6)
CLEAN_FSM="rotate_guard=true ahead_all_legs=true rotate_guard_swept=true rotate_guard_fix_memory=true"
cell() {  # <장면> <칸> <N> [환경 변수=값 ...]
  local scene=$1 c=$2 n=$3 rc ninv
  shift 3
  [ -e "$R/STOP_ALL" ] && { say "STOP_ALL found, skip $scene $c"; exit 3; }
  say "cell ${scene}_$c x$n start ($*) placed=$RS_PLACED"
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
# 청소 카트 칸 셋(2회차와 같은 장면 · 덮어쓰기 · 판 수 · 차례)
cell cartq new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
cell cartw new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
cell cartn new 5 BUILD_DIR="$NEW" FLEET_PARAM_OVERRIDES="$FLEET" GZ_LAUNCH_EXTRA="$CLEAN_LAUNCH" PODE_FSM_OVERRIDES="$CLEAN_FSM"
say "queue done:$RCS"
# 칸 끝 코드(0 모두 합격, 3 판정 못 함 · 무효 포함, 4 불합격 판, 1 설정 · precheck 멈춤)를 함께 남긴다
echo "$(date -Is) built $FULL placed=$RS_PLACED cells:$RCS" > "$R/QUEUE_DONE"
