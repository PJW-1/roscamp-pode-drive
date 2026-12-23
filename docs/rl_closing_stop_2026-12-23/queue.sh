#!/usr/bin/env bash
# README.md 2절의 Isaac 16번. 한 번마다 무거운 작업 잠금을 잡았다 놓는다(그 사이에 다른 세션이 돌 수 있다).
#   bash <C 드라이브의 사본>/queue.sh <얼린 소스 폴더(freeze.sh)> <gpu_run.sh 경로> [seed ...]
# 끝난 것은 건너뛰고, 끝나지 않은 폴더가 있으면 다시 쓰지 않고 멈춘다.
set -u
SRC=$(cd "${1:?frozen source}" && pwd) || exit 2
GPU=${2:?gpu_run.sh}
shift 2
SHA=$(cat "$SRC/SOURCE_SHA") || exit 2
R=${R:-/d/isaac/runs/store_arena/closing_1223/runs}
PY=${PY:-/d/isaac/IsaacLab/.venv/Scripts/python.exe}
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
S=$SRC/learning/store_arena
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
CELL_xcross="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person \
--set mover_splus_prob=1 --set mover_splus_only=1"
CELL_demo1="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 \
--set robot_priority_prob=0.5 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 --set obstacle_demo_counts=1,1"
CK_demohistsym=$S/checkpoints/store_arena_demohistsym/model_2044.pt
CK_escapeE1=$S/checkpoints/store_arena_escape_E1/model_2343.pt
RULE="--closing_stop 0.26,60 --closing_tune lookback_s=1.0,spread_deg=4,closing_mps=0.08,min_rays=2"
mkdir -p "$R"
cd /d/isaac/IsaacLab || exit 2
for seed in "${@:-7}"; do
  for cell in xcross demo1; do
    for model in demohistsym escapeE1; do
      for arm in off on; do
        tag=${model}_${cell}_s${seed}_$arm
        [ -f "$R/$tag/.done" ] && { echo "$tag skip (done)"; continue; }
        [ -e "$R/$tag" ] && { echo "$R/$tag exists without .done: use another R"; exit 2; }
        mkdir -p "$R/$tag"
        ck=CK_$model cargs=CELL_$cell rule=
        [ $arm = on ] && rule=$RULE
        start=$(date +%s)
        # shellcheck disable=SC2086
        bash "$GPU" "closing-stop $tag" "$PY" "$S/play.py" --checkpoint "${!ck}" --out "$R/$tag" --viz none --num_envs 4096 \
          --episodes 1 --seed "$seed" --track 1024 $rule ${!cargs} < /dev/null > "$R/$tag/stdout.log" 2>&1
        rc=$?
        [ $rc = 0 ] && [ -s "$R/$tag/eval.json" ] && [ -s "$R/$tag/rollouts.npz" ] && echo "src=$SHA" > "$R/$tag/.done"
        echo "$tag exit=$rc wall_s=$(($(date +%s) - start)) end=$(date -Iseconds) src=$SHA" | tee -a "$R/queue_status.txt"
        [ -f "$R/$tag/.done" ] || exit 1
      done
    done
  done
done
