#!/usr/bin/env bash
# Person velocity runs: R0 reward + V + person velocity ("r0vp"), training seeds 1 and 2, each 300 iterations
# then evaluations x_cross, demo1, aisle with the d12 arguments. Then person_vel_judge.py against the d12
# runs R0 and R0+V (not retrained). Rule: docs/rl_person_velocity_2026-12-21.md.
# No lock here: run it wrapped by the GPU lock holder, e.g.
#   bash learning/gpu_run.sh "<owner>" bash docs/rl_person_velocity_2026-12-21/queue.sh <SRC> [r0vp_s1 r0vp_s2]
# SRC = frozen copy made by freeze.sh. Results in R (default /d/isaac/runs/store_arena/pv21), never in d12.
set -u
SRC=${1:?frozen source dir (freeze.sh)}
shift
SRC=$(cd "$SRC" && pwd) || exit 2
[ -f "$SRC/SOURCE_SHA" ] && [ -f "$SRC/BASE_SHA" ] || { echo "$SRC: make it with freeze.sh"; exit 2; }
D12_SHA=ec42f744561965a236766d128117d86c0734c61d  # d12 frozen source: everything outside learning/ from it
[ "$(cat "$SRC/BASE_SHA")" = "$D12_SHA" ] || { echo "$SRC is not built on the d12 source $D12_SHA"; exit 2; }
SHA=$(cat "$SRC/SOURCE_SHA")
HERE=$SRC/learning/store_arena
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
R=${R:-/d/isaac/runs/store_arena/pv21}
D12=${D12:-/d/isaac/runs/store_arena/d12}
PAUSE_S=${PAUSE_S:-60}
ITERS=${ITERS:-300}
NUM_ENVS=${NUM_ENVS:-4096}
EVAL_ENVS=${EVAL_ENVS:-4096}
CELLS=${CELLS:-xcross demo1 aisle}  # only a smoke run shortens it
PARENT=${PARENT:-/d/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt}
RUNS=${*:-r0vp_s1 r0vp_s2}
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
# absolute paths before anything is written (the queue changes directory later)
# the same normalisation for both (Git Bash: C:/x and /c/x are one folder)
absp() { realpath -m "$(cygpath -u "$1" 2>/dev/null || echo "$1")"; }
[ -d "$D12" ] || { echo "no d12 folder $D12"; exit 2; }
DD=$(absp "$D12") && R=$(absp "$R") && SA=$(absp "$SRC") || exit 2
# Windows folders ignore case: compare in lower case. SRC too (python writes __pycache__ next to it)
case "${R,,}/" in "${DD,,}"/*) echo "R must not be inside d12"; exit 2 ;; esac
case "${SA,,}/" in "${DD,,}"/*) echo "SRC must not be inside d12"; exit 2 ;; esac
D12=$DD
mkdir -p "$R"
if [ -f "$R/queue_status.txt" ] && grep -v " src=$SHA\$" "$R/queue_status.txt" | grep -q .; then
  echo "$R has runs from another source copy: use a new result folder (R=...)"; exit 2
fi

# same as docs/rl_vision_d_stage_2026-12-02/queue.sh (d12): demohistsym settings, S+ 0.3, V
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
TRAIN_BASE="$OBS --set speed_cap_range=0.08,0.16 --set w_action_rate=-0.05 --set w_w_flip=-0.5 \
--set robot_max=2 --set robot_priority_prob=0.5 --set handover_start_prob=0.15 --set near_wall_m=0.08 \
--set w_near_wall=-0.2 --set obstacle_demo_share=0.5 --set mover_cross_prob=0.5 --set robot_cleaner_prob=0.5"
SPLUS="--set mover_splus_prob=0.3"
VIS="--set vision_obs=1"
PVEL="--set person_vel_obs=1"  # the only new key
CELL_xcross="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person \
--set mover_splus_prob=1 --set mover_splus_only=1"
CELL_demo1="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 \
--set robot_priority_prob=0.5 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CELL_aisle="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_prob=0 --set obstacle_demo_share=1 \
--set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"

# start point: demohistsym + 8 vision + 3 velocity cells, first-layer weights 0 (acts as demohistsym)
INIT=$R/init_demohistsym_vision_pvel_${SHA:0:12}.pt
make_init() {
  [ -f "$INIT" ] && return 0
  # shellcheck disable=SC2086
  "$PY" "$HERE/widen_checkpoint.py" "$PARENT" "$INIT" --add_vision $OBS --set speed_cap_range=0.08,0.16 \
    $VIS $PVEL || return 1
}

ok_mark() {
  awk -v t="$1" -v src="src=$SHA" '$1 == t { s = $2; c = $NF } END { exit !(s == "exit=0" && c == src) }' \
    "$R/queue_status.txt" 2>/dev/null
}
step() {  # tag, result file, command... (FORCE=1 reruns a finished step)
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

first=1
for run in $RUNS; do
  case "$run" in r0vp_s[12]) ;; *) echo "unknown run $run"; exit 2 ;; esac
  seed=${run##*_s}
  sets="$TRAIN_BASE $SPLUS $VIS $PVEL"
  evx="$VIS $PVEL"
  all_done=1
  for t in "t_$run:run.json" $(for c in $CELLS; do echo "e_${run}_$c:eval.json"; done); do
    { [ -f "$R/${t%%:*}/${t##*:}" ] && ok_mark "${t%%:*}"; } || all_done=0
  done
  [ $all_done -eq 1 ] && [ "${FORCE:-0}" != 1 ] && { echo "$run skip (done)"; continue; }
  [ $first -eq 1 ] || sleep "$PAUSE_S"
  first=0
  cd /d/isaac/IsaacLab || exit 1
  make_init || { echo "widen failed"; exit 1; }
  mkdir -p "$R/t_$run"
  cat > "$R/t_$run/pv21_meta.json" <<META
{"run": "$run", "source_sha": "$SHA", "base_sha": "$(cat "$SRC/BASE_SHA")", "source_dir": "$SRC",
 "init": "$INIT", "seed": $seed, "iterations": $ITERS, "num_envs": $NUM_ENVS, "sets": "$sets",
 "started": "$(date -Iseconds)"}
META
  ran=0
  if [ "${FORCE:-0}" = 1 ] && ls "$R/t_$run"/model_*.pt > /dev/null 2>&1; then
    echo "t_$run has checkpoints: FORCE=1 would evaluate an old one; use a new R"; exit 2
  fi
  # shellcheck disable=SC2086
  step "t_$run" "$R/t_$run/run.json" "$PY" "$HERE/train.py" --out "$R/t_$run" --viz none \
    --num_envs "$NUM_ENVS" --max_iterations "$ITERS" --seed "$seed" --init "$INIT" --init_std 0.3 \
    --symmetry aug $sets || { echo "t_$run failed; stopping"; exit 1; }
  "$PY" "$HERE/d_stage_judge.py" first50 "$R/t_$run" || echo "t_$run: first50 failed (continuing)"
  ck=$(ls -1v "$R/t_$run"/model_*.pt | tail -1)
  force=$ran
  for cell in $CELLS; do
    eval "cargs=\$CELL_$cell"
    # shellcheck disable=SC2086
    FORCE=$force step "e_${run}_$cell" "$R/e_${run}_$cell/eval.json" "$PY" "$HERE/play.py" --out "$R/e_${run}_$cell" \
      --viz none --checkpoint "$ck" --num_envs "$EVAL_ENVS" --episodes 1 --seed 7 $cargs $evx \
      || { echo "e_${run}_$cell failed; stopping"; exit 1; }
  done
done
mkdir -p "$R/judge"
"$PY" "$HERE/person_vel_judge.py" "$R" "$D12" "$R/judge/person_vel_judge.json" "$R/judge/person_vel_judge.md"
exit $?
