#!/usr/bin/env bash
# bag 열 개를 네 개씩 나란히 재생한다(도메인 70 ~ 73, 이 PC 안에서만). 사용: run_replay.sh <결과 폴더> <12-16 bag을 푼 폴더> [이름...]
set -u
here=$(dirname "$(readlink -f "$0")"); repo=$(readlink -f "$here/../../..")
out=$1 b16=$2; shift 2; want=" $* "
set +u; source /opt/ros/jazzy/setup.bash; set -u
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
h=$HOME/real_1214 l14=$repo/results/2026-12-14 l16=$repo/results/2026-12-16/real_1216/robot
jobs_=(
"s8 pode3 $h/step8/robot/pode3/1214_s8_run1/1214_s8_run1_0.mcap $l14/real_s8_integrated/robot/pode3/launch_201342.log"
"na6 pode1 $b16/pode1_1216_na6/1216_na6_0.mcap $l16/pode1/1216_na6_launch_182838.log"
"dock3p1 pode1 $h/step6/robot_bags_dock3/pode1/1214_s6_dock3_0.mcap $l14/real_s6_dock3/robot_logs/pode1_launch_173351.log"
"dock3p3 pode3 $h/step6/robot_bags_dock3/pode3/1214_s6_dock3_0.mcap $l14/real_s6_dock3/robot_logs/pode3_launch_173440.log"
"dock2p1 pode1 $h/step6/robot_bags/pode1_1214_s6_dock2/1214_s6_dock2_0.mcap $l14/real_s6_dock/robot_logs/pode1_launch_164941.log"
"dock2p3 pode3 $h/step6/robot_bags/pode3_1214_s6_dock2_p3/1214_s6_dock2_p3_0.mcap $l14/real_s6_dock/robot_logs/pode3_launch_165549.log"
"na3 pode3 $b16/pode3_1216_na3/1216_na3_0.mcap $l16/pode3/1216_na3_launch_163003.log"
"na4 pode3 $b16/pode3_1216_na4/1216_na4_0.mcap $l16/pode3/1216_na4_launch_164355.log"
"na5 pode3 $b16/pode3_1216_na5/1216_na5_0.mcap $l16/pode3/1216_na5_launch_175225.log"
"fix1 pode1 $b16/pode1_1216_fix1/1216_fix1_0.mcap $b16/pode1_1216_fix1/1216_fix1_launch_201806.log"
)
maps=$repo/sim/fleet_gz_sim/maps
lane() {  # 도메인, 일 번호들
  local d=$1 i name robot bag log; shift
  for i in "$@"; do
    read -r name robot bag log <<< "${jobs_[$i]}"
    [ "$want" = "  " ] || [[ $want == *" $name "* ]] || continue
    rm -rf "${out:?}/$name"; mkdir -p "$out/$name"
    ROS_DOMAIN_ID=$d python3 "$here/replay_inflation.py" "$robot" "$bag" "$log" \
      "$repo/pode/pode_nav_config/params/nav2_params.yaml" "$maps/arena_v7_a1.yaml" "$maps/arena_v7_keepout.yaml" \
      "$out/$name" > "$out/$name/run.log" 2>&1
    echo "$(date +%T) $name rc $? $(wc -l < "$out/$name/asks.jsonl" 2>/dev/null) $(tail -1 "$out/$name/run.log" | cut -c1-120)"
  done
}
lane 70 0 6 & lane 71 1 7 9 & lane 72 2 4 & lane 73 3 5 8 & wait
