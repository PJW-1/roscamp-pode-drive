#!/usr/bin/env bash
# RL D단계 (합친 방식) 8판 큐: {R0, R2} × {V 없음, V 있음} × 학습 seed {1, 2}.
# 판마다 무거운 작업 잠금 (.heavy_run.lock) 을 잡고 학습 300번 + 평가 3칸 (x_cross, demo1, aisle) 을 돌린 뒤 푼다.
# .heavy_run.queue/ 에 파일이 있거나 잠금을 다른 작업이 잡고 있으면 RETRY_S 마다 다시 본다.
# 모든 판은 고정 사본 SRC (freeze.sh 로 만든 D:/isaac/runs/store_arena/d12/src_<sha>) 에서 돈다.
# 끝나면 판정식 (learning/store_arena/d_stage_judge.py) 을 돌려 $R/judge/d_stage_judge.{json,md} 를 남긴다.
# 사용: bash docs/rl_vision_d_stage_2026-12-02/queue.sh <SRC> [판 ...]   (판을 안 주면 8판 모두, 아래 순서)
# 기준: docs/rl_vision_d_stage_2026-12-02.md
set -u
SRC=${1:?frozen source dir (freeze.sh)}
shift
SRC=$(cd "$SRC" && pwd) || exit 2
[ -f "$SRC/SOURCE_SHA" ] || { echo "$SRC has no SOURCE_SHA: make it with freeze.sh"; exit 2; }
SHA=$(cat "$SRC/SOURCE_SHA")
HERE=$SRC/learning/store_arena
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
LOCK=${LOCK:-/c/Users/pjw/ros2camp/.heavy_run.lock}
QDIR=${QDIR:-/c/Users/pjw/ros2camp/.heavy_run.queue}
R=${R:-/d/isaac/runs/store_arena/d12}
QNAME=${QNAME:-rl-d12}
PAUSE_S=${PAUSE_S:-60}
RETRY_S=${RETRY_S:-30}
ITERS=${ITERS:-300}
NUM_ENVS=${NUM_ENVS:-4096}
EVAL_ENVS=${EVAL_ENVS:-4096}
CELLS=${CELLS:-xcross demo1 aisle}  # 스모크만 줄인다
PARENT=${PARENT:-/d/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt}
RUNS=${*:-r0_s1 r2_s1 r0v_s1 r2v_s1 r0_s2 r2_s2 r0v_s2 r2v_s2}
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
mkdir -p "$R"
# 결과 폴더 하나에는 고정 사본 하나: 다른 사본의 기록이 있으면 섞지 않게 멈춘다 (판정은 폴더 안 평가를 모두 읽음)
if [ -f "$R/queue_status.txt" ] && grep -v " src=$SHA\$" "$R/queue_status.txt" | grep -q .; then
  echo "$R has runs from another source copy: use a new result folder (R=...)"; exit 2
fi

# demohistsym (n26/t_demo_hist_sym/run_config.json) 의 관측 · 보상 · 장면 설정 그대로
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
TRAIN_BASE="$OBS --set speed_cap_range=0.08,0.16 --set w_action_rate=-0.05 --set w_w_flip=-0.5 \
--set robot_max=2 --set robot_priority_prob=0.5 --set handover_start_prob=0.15 --set near_wall_m=0.08 \
--set w_near_wall=-0.2 --set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5"
SPLUS="--set mover_splus_prob=0.3"
R2="--set w_time=-0.1 --set w_arrival=100 --set w_collision=-100 --set w_person_collision=-300 \
--set person_near_m=0.10 --set w_person_near=-2.0"
VIS="--set vision_obs=1"
# 평가 칸 (4096 env, 에피소드 하나, 평가 seed 7)
CELL_xcross="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person \
--set mover_splus_prob=1 --set mover_splus_only=1"
CELL_demo1="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 \
--set robot_priority_prob=0.5 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CELL_aisle="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_prob=0 --set obstacle_demo_share=1 \
--set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"

# V 있음 판의 시작점: demohistsym 에 V 8칸을 끼운 것 (widen_checkpoint.py --add_vision, 첫 층 가중치 0)
INIT_V=$R/init_demohistsym_vision_${SHA:0:12}.pt  # 사본마다 따로 (그 사본의 widen 으로 만든 것만 씀)
make_init_v() {
  [ -f "$INIT_V" ] && return 0
  # shellcheck disable=SC2086
  "$PY" "$HERE/widen_checkpoint.py" "$PARENT" "$INIT_V" --add_vision $OBS --set speed_cap_range=0.08,0.16 \
    $VIS || return 1
}

# 끝난 작업 = 그 작업의 마지막 기록이 exit=0 이고 같은 고정 사본 (src=<SHA>) 에서 돈 것
ok_mark() {
  awk -v t="$1" -v src="src=$SHA" '$1 == t { s = $2; c = $NF } END { exit !(s == "exit=0" && c == src) }' \
    "$R/queue_status.txt" 2>/dev/null
}
step() {  # 작업 이름, 결과 파일, 명령... (FORCE=1 이면 끝났어도 다시)
  local tag=$1 out=$2
  shift 2
  if [ "${FORCE:-0}" != 1 ] && [ -f "$out" ] && ok_mark "$tag"; then echo "$tag skip (done)"; return 0; fi
  ran=1
  mkdir -p "$R/$tag"
  local start rc
  start=$(date +%s)
  "$@" < /dev/null > "$R/$tag/stdout.log" 2>&1
  rc=$?
  echo "$tag exit=$rc wall_s=$(( $(date +%s) - start )) $(date -Iseconds) src=$SHA" | tee -a "$R/queue_status.txt"
  return $rc
}
release() { [ "$(cut -d' ' -f1-2 "$LOCK/owner" 2>/dev/null)" = "$QNAME $1" ] && rm -rf "$LOCK"; }

first=1
for run in $RUNS; do
  case "$run" in r0_s[12]|r2_s[12]|r0v_s[12]|r2v_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
  seed=${run##*_s}
  reward=${run%%_*}
  sets="$TRAIN_BASE $SPLUS"
  init=$PARENT
  evx=""
  case "$reward" in r2|r2v) sets="$sets $R2" ;; esac
  case "$reward" in *v) sets="$sets $VIS"; init=$INIT_V; evx="$VIS" ;; esac
  all_done=1
  for t in "t_$run:run.json" $(for c in $CELLS; do echo "e_${run}_$c:eval.json"; done); do
    { [ -f "$R/${t%%:*}/${t##*:}" ] && ok_mark "${t%%:*}"; } || all_done=0
  done
  [ $all_done -eq 1 ] && { echo "$run skip (done)"; continue; }
  [ $first -eq 1 ] || sleep "$PAUSE_S"
  first=0
  until [ -z "$(ls -A "$QDIR" 2>/dev/null)" ] && mkdir "$LOCK" 2>/dev/null; do
    echo "$run: waiting (queue: $(ls -A "$QDIR" 2>/dev/null | tr '\n' ' '); lock: $(cat "$LOCK/owner" 2>/dev/null)); retry in $RETRY_S s"
    sleep "$RETRY_S"
  done
  echo "$QNAME $run $(date -Iseconds) (RL D단계 8판, src $SHA)" > "$LOCK/owner"
  trap "release $run" EXIT
  cd /d/isaac/IsaacLab || exit 1
  if [ "$init" = "$INIT_V" ]; then make_init_v || { echo "widen failed"; exit 1; }; fi
  mkdir -p "$R/t_$run"
  cat > "$R/t_$run/d12_meta.json" <<EOF
{"run": "$run", "source_sha": "$SHA", "source_dir": "$SRC", "init": "$init", "seed": $seed,
 "iterations": $ITERS, "num_envs": $NUM_ENVS, "sets": "$sets", "started": "$(date -Iseconds)"}
EOF
  ran=0
  # shellcheck disable=SC2086
  step "t_$run" "$R/t_$run/run.json" "$PY" "$HERE/train.py" --out "$R/t_$run" --viz none \
    --num_envs "$NUM_ENVS" --max_iterations "$ITERS" --seed "$seed" --init "$init" --init_std 0.3 \
    --symmetry aug $sets || { echo "t_$run failed; stopping"; exit 1; }
  "$PY" "$HERE/d_stage_judge.py" first50 "$R/t_$run" || echo "t_$run: first50 failed (continuing)"
  ck=$(ls -1v "$R/t_$run"/model_*.pt | tail -1)
  force=$ran  # 학습을 이번에 다시 했으면 그 평가도 모두 다시
  for cell in $CELLS; do
    eval "cargs=\$CELL_$cell"
    # shellcheck disable=SC2086
    FORCE=$force step "e_${run}_$cell" "$R/e_${run}_$cell/eval.json" "$PY" "$HERE/play.py" --out "$R/e_${run}_$cell" \
      --viz none --checkpoint "$ck" --num_envs "$EVAL_ENVS" --episodes 1 --seed 7 $cargs $evx \
      || { echo "e_${run}_$cell failed; stopping"; exit 1; }
  done
  trap - EXIT
  release "$run"
done
mkdir -p "$R/judge"
"$PY" "$HERE/d_stage_judge.py" judge "$R" "$R/judge/d_stage_judge.json" "$R/judge/d_stage_judge.md"
exit $?
