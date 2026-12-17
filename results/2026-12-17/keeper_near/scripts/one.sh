#!/usr/bin/env bash
# 달림 하나를 노드 묶음과 함께 띄워 재생하고 내린다: one.sh <칸 off|on|h05|h10> <달림> <요청 늦춤> <도메인> <out 폴더> <푼 bag 폴더>
# ROS와 fleet_interfaces 설치본을 먼저 source한다. plan_keep · peer_obstacles는 이 트리의 코드로 돈다
set -u
cell=$1 drive=$2 phase=$3 out=$5 bags=$6
here=$(dirname "$(readlink -f "$0")"); repo=$(readlink -f "$here/../../../..")
export ROS_DOMAIN_ID=$4 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
[ "$ROS_DOMAIN_ID" != 6 ] || exit 2
export PYTHONPATH=$repo/pode/pode_plan_keep:$repo/pode/pode_peer_obstacles:$PYTHONPATH
# off · on은 오전 판 그대로(on = 거리만 봄), h05 · h10은 ../../keeper_near_hold의 두 후보
case $cell in off) near='0.0 0.0 0.0' ;; on) near='0.5 0.0 0.0' ;; h05) near='0.5 0.10 0.5' ;; h10) near='0.5 0.10 1.0' ;; *) exit 2 ;; esac
read -r near skip hold <<< "$near"
read -r me cleaner < <(cd "$here" && python3 -c "from drives import DRIVES, RUNS; print(*RUNS[DRIVES['$drive'][0]][1:3])")
[ -n "$me" ] || exit 2
name=${cell}_${drive}_p${phase/./}; mkdir -p "$out"
[ ! -e "$out/$name" ] && [ ! -e "$out/$name.log" ] || { echo "$name: 결과가 이미 있다"; exit 2; }
log=$out/$name.log; y=$out/$name.yaml
python3 "$here/make_replay_params.py" "$repo" "$me" "$y" || exit 1
ns=(--ros-args -r __ns:=/$me -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true)
pids=()
up() { "$@" >> "$log" 2>&1 & pids+=($!); }
for e in nav2_map_server/map_server:map_server nav2_map_server/map_server:keepout_mask_server \
    nav2_map_server/costmap_filter_info_server:costmap_filter_info_server nav2_planner/planner_server:planner_server; do
  up "/opt/ros/jazzy/lib/${e%%:*}" "${ns[@]}" -r __node:="${e##*:}" --params-file "$y"
done
up python3 -c 'from pode_plan_keep.node import main; main()' "${ns[@]}" -p timed:=true -p near_block_m:=$near -p near_skip_m:=$skip -p near_hold_s:=$hold
up python3 -c 'from pode_peer_obstacles.node import main; main()' "${ns[@]}" -p robot_id:=$me -p robots:=$cleaner,$me
python3 "$here/replay.py" "$bags" "$drive" "$phase" "$out/$name" >> "$log" 2>&1 & player=$!
# tf가 흐르기 시작한 뒤에 켠다(전역 costmap은 켤 때 로봇 자리를 기다리다 실패한다)
until grep -q "^playing" "$log" || ! kill -0 $player 2> /dev/null; do sleep 0.1; done
sleep 3  # planner가 /clock을 받기 전에 켜면 시계가 0에서 뛰어 tf 기다림이 바로 끝난다
up /opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager "${ns[@]}" -p autostart:=true \
  -p "node_names:=[map_server,keepout_mask_server,costmap_filter_info_server,planner_server]"
wait $player; rc=$?
# 이 스크립트가 띄운 것만 내린다
kill -TERM "${pids[@]}" 2> /dev/null
for _ in $(seq 50); do
  left=; for p in "${pids[@]}"; do kill -0 "$p" 2> /dev/null && left=1; done
  [ -n "$left" ] || break; sleep 0.1
done
[ -z "$left" ] || kill -KILL "${pids[@]}" 2> /dev/null
wait 2> /dev/null
echo "$name rc $rc"
exit $rc
