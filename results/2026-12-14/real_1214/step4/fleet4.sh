#!/usr/bin/env bash
# 4단계 관제(6.3절): 청소 로봇 하나. CLEAN_LAPS_END가 나오면 Ctrl+C
source ~/real_1214/step4/env4.sh
source $K/pc_env.sh || exit 1
P=$OUT/fleet_params_$TAG.yaml
[ -e ~/real_1214/step4/ready_$TAG ] || { echo "멈춤: prep4.sh가 끝까지 성공하지 않았다(ready_$TAG 없음)"; exit 1; }
rm -f ~/real_1214/step4/ready_$TAG && [ ! -e ~/real_1214/step4/ready_$TAG ] || { echo "멈춤: 준비 표지를 못 지움"; exit 1; }
echo "== $(date +%T) 관제 $TAG (commit $(git -C $REL rev-parse --short HEAD))"
exec ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_robots:=none \
  robots:=$CL cleaners:=$CL map_file:=v7 scenario:=$OUT/cleaner_solo_pode2.yaml monitor:=false \
  dock_wait_robots:=$CL params_file:=$P record:=$OUT/fleet_$TAG.jsonl result_dir:=$OUT/result_$TAG
