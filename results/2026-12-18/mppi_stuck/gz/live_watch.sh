#!/usr/bin/env bash
# 판이 도는 동안 로봇마다 실제로 뜬 진행 검사 · MPPI 잡음 값을 다시 묻는다(live_params2.txt).
# run.sh의 첫 질의(live_params.txt)는 관제가 뜨자마자 나가서 노드가 아직 없을 수 있다(p_1 pode1 "Node not found").
# 쓰는 법: live_watch.sh &  (판 묶음이 끝나면 kill). 판 폴더마다 한 번, 관제가 뜬 뒤 20 s에 묻고, 못 찾으면 3번까지 다시 묻는다
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1; source "${SRC:-$HOME/gg_build/mppi1218/src}/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=62 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ROOT=${GZ_OUT:-$HOME/gz_runs/mppi1218}
KEYS="progress_checker.plugin progress_checker.movement_time_allowance progress_checker.required_movement_angle FollowPathMPPI_G_settle_A3_e_f_g.regenerate_noises"
while true; do
  for d in "$ROOT"/*/; do
    [ -e "$d/live_params2.txt" ] || [ ! -e "$d/launch.log" ] || grep -q "^end:" "$d/meta.txt" 2>/dev/null && continue
    grep -q "fleet_manager_node-[0-9]*\]: process started" "$d/launch.log" || continue
    sleep 20
    for r in pode1 pode2 pode3; do for k in $KEYS; do
      for try in 1 2 3 4; do
        got=$(timeout 20 ros2 param get /$r/controller_server $k 2>&1 | tr '\n' ' ')
        [[ $got == *"Node not found"* || -z $got ]] || break; sleep 3
      done
      echo "$r $k $got"
    done; done > "$d/live_params2.tmp" && mv "$d/live_params2.tmp" "$d/live_params2.txt"
    echo "$(date +%T) $(basename "$d") live params asked again"
  done
  sleep 10
done
