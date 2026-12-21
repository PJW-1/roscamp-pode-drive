#!/usr/bin/env bash
# 3단계 판(plan_escape.md). GPU 잠금은 쥐지 않는다: learning/gpu_run.sh로 감싸 부른다.
#   bash learning/gpu_run.sh "<소유자>" bash results/2026-12-21/isaac_escape/esc_queue.sh <SRC> base
#   ... esc_queue.sh <SRC> check <E0|E1|E1B|E2>   작은 확인(256 env, 20번, seed 3)
#   ... esc_queue.sh <SRC> train <E0|E1|E1B|E2>   seed 1 · 2 학습(4096 env, 300번) + 보류 자세 평가
#   ... esc_queue.sh <SRC> ref <E0|E1|E1B|E2>     평소 장면 참고 평가(기존과 새 정책, 1024 env)
# SRC = esc_freeze.sh가 만든 고정 사본. 결과는 R(기본 D:/isaac/runs/store_arena/esc21/runs)에 쓰고 n26에는 쓰지 않는다.
# 한 R에는 한 고정 사본(SHA)의 결과만 둔다(R/SOURCE_SHA). 단계가 성공하면 그 폴더에 .done(SHA와 체크포인트)을 쓰고,
# 이미 끝난 단계는 .done이 같은 SHA · 체크포인트이고 결과 파일이 있을 때만 건너뛴다. 결과 파일은 그 실행이 새로 쓴 것만 인정한다.
# 한 단계라도 실패하면 나머지를 돌린 뒤 종료 코드 1로 끝난다.
# 시험: bash results/2026-12-21/isaac_escape/test_esc_queue.sh
set -u
SRC=$(cd "${1:?frozen source (esc_freeze.sh)}" && pwd) || exit 2
STAGE=${2:?base, check, train or ref}
CAND=${3:-}
case "$STAGE" in base|check|train|ref) ;; *) echo "stage: base, check, train or ref"; exit 2 ;; esac
[ -f "$SRC/SOURCE_SHA" ] || { echo "$SRC: make it with esc_freeze.sh"; exit 2; }
SHA=$(cat "$SRC/SOURCE_SHA")
S=$SRC/learning/store_arena
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
R=${R:-/d/isaac/runs/store_arena/esc21/runs}
P=${P:-/d/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt}
case "$(realpath -m "$R")/" in */n26/*) echo "R must not be inside n26"; exit 2 ;; esac
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
mkdir -p "$R"
if [ -f "$R/SOURCE_SHA" ]; then
  [ "$(cat "$R/SOURCE_SHA")" = "$SHA" ] || { echo "$R has results from another source copy: use a new R"; exit 2; }
elif [ -n "$(ls -A "$R")" ]; then
  echo "$R is not empty and has no SOURCE_SHA: use a new R"; exit 2
else
  echo "$SHA" > "$R/SOURCE_SHA"
fi
FAIL=0

OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
# n26/t_demo_hist_sym/run_config.json의 --set 16개
BASE="$OBS --set speed_cap_range=0.08,0.16 --set w_action_rate=-0.05 --set w_w_flip=-0.5 --set robot_max=2 \
--set robot_priority_prob=0.5 --set handover_start_prob=0.15 --set near_wall_m=0.08 --set w_near_wall=-0.2 \
--set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5"
HELD="$OBS --set obstacle_demo_share=0.5 --set robot_max=2 --set robot_priority_prob=0.5 --set speed_cap_range=0.12,0.12 \
--set stuck_start_prob=1 --set stuck_set=heldout --set stuck_eval=1"
CELL_xcross="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person \
--set mover_splus_prob=1 --set mover_splus_only=1"
CELL_demo1="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 \
--set robot_priority_prob=0.5 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CELL_aisle="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_prob=0 --set obstacle_demo_share=1 \
--set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
cand_sets() {
  case "$1" in
    E0) echo "--set stuck_start_prob=0.5" ;;
    E1) echo "--set stuck_start_prob=0.5 --set w_escape_shaping=5" ;;
    E1B) echo "--set stuck_start_prob=0.5 --set w_escape_shaping=5 --set escape_free_back=1" ;;
    E2) echo "--set stuck_start_prob=0.5 --set w_escape_bonus=3 --set escape_free_back=1" ;;
    *) return 1 ;;
  esac
}
last_model() { ls "$1"/model_*.pt 2>/dev/null | sed 's/.*model_\([0-9]*\)\.pt/\1 &/' | sort -n | tail -1 | cut -d' ' -f2; }
done_ok() {  # 이름, 체크포인트, 결과 파일 글롭: .done이 같은 SHA · 체크포인트이고 결과 파일이 있으면 0
  [ "$(cat "$R/$1/.done" 2>/dev/null)" = "src=$SHA ck=$2" ] && compgen -G "$R/$1/$3" > /dev/null
}
fresh() {  # 폴더, 결과 파일 글롭: .start 뒤에 쓴 결과 파일이 있으면 0
  [ -n "$(find "$1" -maxdepth 1 -name "$2" -newer "$1/.start" 2>/dev/null | head -1)" ]
}
step() {  # 이름, 체크포인트, 결과 파일 글롭, 명령...
  local tag=$1 ck=$2 out=$3; shift 3
  if done_ok "$tag" "$ck" "$out"; then echo "$tag skip (done)"; return 0; fi
  mkdir -p "$R/$tag"
  rm -f "$R/$tag/.done"
  touch "$R/$tag/.start"
  sleep 1  # 파일 시각이 초 단위일 수 있어 .start보다 확실히 뒤에 쓰이게
  local start rc; start=$(date +%s)
  "$@" < /dev/null > "$R/$tag/stdout.log" 2>&1
  rc=$?
  if [ $rc = 0 ] && ! fresh "$R/$tag" "$out"; then rc=99; fi  # 끝났지만 이번에 쓴 결과 파일이 없음
  [ $rc = 0 ] && echo "src=$SHA ck=$ck" > "$R/$tag/.done"
  echo "$tag exit=$rc wall_s=$(( $(date +%s) - start )) end=$(date -Iseconds) src=$SHA ck=$ck" | tee -a "$R/queue_status.txt"
  [ $rc = 0 ] || FAIL=1
  return $rc
}
held() {  # 이름, 체크포인트, 더할 인자...
  local tag=$1 ck=$2; shift 2
  # shellcheck disable=SC2086
  step "$tag" "$ck" eval.json "$PY" "$S/play.py" --checkpoint "$ck" --out "$R/$tag" --viz none --num_envs 781 --episodes 1 --seed 7 $HELD "$@"
}
cd /d/isaac/IsaacLab || exit 2
case "$STAGE" in
  base)
    held e_old_held "$P"
    held e_rule_held "$P" --policy rule_backoff ;;
  check)
    SETS=$(cand_sets "$CAND") || { echo "candidate E0, E1, E1B or E2"; exit 2; }
    # shellcheck disable=SC2086
    step "chk_$CAND" "$P" "model_*.pt" "$PY" "$S/train.py" --out "$R/chk_$CAND" --viz none --num_envs 256 --max_iterations 20 --seed 3 \
      --init "$P" --init_std 0.3 --symmetry aug $BASE $SETS ;;
  train)
    SETS=$(cand_sets "$CAND") || { echo "candidate E0, E1, E1B or E2"; exit 2; }
    for k in 1 2; do
      # shellcheck disable=SC2086
      step "t_esc_${CAND}_s$k" "$P" "model_*.pt" "$PY" "$S/train.py" --out "$R/t_esc_${CAND}_s$k" --viz none --num_envs 4096 \
        --max_iterations 300 --seed $k --init "$P" --init_std 0.3 --symmetry aug $BASE $SETS || continue
      held "e_${CAND}_s${k}_held" "$(last_model "$R/t_esc_${CAND}_s$k")"
    done ;;
  ref)
    for cell in demo1 aisle xcross; do
      eval "cargs=\$CELL_$cell"
      # shellcheck disable=SC2086
      step "r_old_$cell" "$P" eval.json "$PY" "$S/play.py" --checkpoint "$P" --out "$R/r_old_$cell" --viz none --num_envs 1024 --episodes 1 --seed 7 $cargs
      for k in 1 2; do
        ck=$(last_model "$R/t_esc_${CAND}_s$k"); [ -n "$ck" ] || { echo "no model in t_esc_${CAND}_s$k"; FAIL=1; continue; }
        # shellcheck disable=SC2086
        step "r_${CAND}_s${k}_$cell" "$ck" eval.json "$PY" "$S/play.py" --checkpoint "$ck" --out "$R/r_${CAND}_s${k}_$cell" --viz none \
          --num_envs 1024 --episodes 1 --seed 7 $cargs
      done
    done ;;
esac
exit $FAIL
