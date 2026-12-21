#!/bin/bash
# 2단계에서 창으로 볼 장면이 지금 가지 · demohistsym 정책으로 도는지 창 없이 미리 돌려 본다(64 env, 에피소드 1).
# 사용(Git Bash, 저장소 뿌리에서): bash learning/gpu_run.sh "step2 dry" bash results/2026-12-21/isaac_escape/step2_dry.sh
S=$(cd "$(dirname "$0")/../../../learning/store_arena" && pwd)
OUT=/d/isaac/runs/store_arena/esc21
CK=/d/isaac/runs/store_arena/n26/t_demo_hist_sym/model_2044.pt
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
DEMO1="--set speed_cap_range=0.12,0.12 --set robot_max=2 --set robot_min=2 --set robot_cleaner_prob=1 --set robot_priority_prob=0.5 \
--set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 --set obstacle_demo_share=1 --set obstacle_demo_aisle_prob=1 \
--set obstacle_demo_counts=1,1"
CROSS="--set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person --set mover_prob=1.0 --set mover_cross_prob=1.0 \
--set obstacle_max=0"
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1
cd /d/isaac/IsaacLab || exit 1
mkdir -p "$OUT"
for cell in demo1 cross; do
  [ $cell = demo1 ] && cargs=$DEMO1 || cargs=$CROSS
  start=$(date +%s)
  # shellcheck disable=SC2086
  .venv/Scripts/python.exe "$S/play.py" --checkpoint "$CK" --out "$OUT/step2_dry_$cell" --viz none --num_envs 64 --episodes 1 --seed 7 \
    $OBS $cargs > "$OUT/step2_dry_$cell.log" 2>&1
  echo "$cell exit=$? wall_s=$(( $(date +%s) - start ))"
done
