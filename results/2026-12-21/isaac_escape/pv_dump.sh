#!/bin/bash
# 4단계 스모크 모델로 xcross 64 env 관측 덤프: 속도 3칸(124~126)에 값이 들어오는지 본다
SRC=/d/isaac/runs/store_arena/pv21/src_1bcd2cfe5032/learning/store_arena
OUT=/d/isaac/runs/store_arena/pv21_smoke/dump_xcross_s1
OBS="--set prev_action_obs=1 --set critic_privileged=1 --set speed_cap_obs=1 --set lidar_frames=3 --set lidar_stride_steps=4"
CELL="$OBS --set speed_cap_range=0.12,0.12 --set robot_max=0 --set mover_kinds=person --set mover_splus_prob=1 --set mover_splus_only=1"
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES PXR_WORK_THREAD_LIMIT=1  # 저장소 큐 스크립트와 같은 줄
cd /d/isaac/IsaacLab || exit 2
/d/isaac/IsaacLab/.venv/Scripts/python.exe $SRC/play.py --out $OUT --viz none \
  --checkpoint /d/isaac/runs/store_arena/pv21_smoke/t_r0vp_s1/model_2046.pt --num_envs 64 --episodes 1 --seed 7 \
  $CELL --set vision_obs=1 --set person_vel_obs=1 --dump_obs 400 > $OUT.log 2>&1
echo "play exit=$?"
