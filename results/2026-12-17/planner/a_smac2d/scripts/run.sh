#!/usr/bin/env bash
# A-1 재생 다섯 판을 나란히 돈다: run.sh <푼 bag 폴더> <결과 폴더>. ROS와 fleet_interfaces 설치본을 먼저 source한다. 도메인 81 ~ 85, 이 PC 안에서만
set -u
here=$(dirname "$(readlink -f "$0")"); repo=$(readlink -f "$here/../../../../.."); bags=$1 out=$2
export PYTHONPATH=$repo/pode/pode_peer_obstacles:$PYTHONPATH
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
s8=$repo/results/2026-12-14/real_s8_integrated/robot/pode3/launch_201342.log d16=$repo/results/2026-12-16/real_1216/robot
d=81
for row in "s8 pode3 $s8" "na3 pode3 $d16/pode3/1216_na3_launch_163003.log" "na4 pode3 $d16/pode3/1216_na4_launch_164355.log" \
    "na5 pode3 $d16/pode3/1216_na5_launch_175225.log" "na6 pode1 $d16/pode1/1216_na6_launch_182838.log"; do
  read -r name robot log <<< "$row"
  if [ ! -e "$out/$name" ]; then
    mkdir -p "$out/$name"
    ROS_DOMAIN_ID=$d python3 "$here/replay_paths.py" "$robot" "$bags/${name}_robot.mcap" "$bags/${name}_pc.mcap" "$log" "$repo/tools/real_pode/maps/arena_v7_a1.yaml" \
      "$repo/tools/real_pode/maps/arena_v7_keepout.yaml" "$out/$name" > "$out/$name/run.log" 2>&1 &
  fi
  d=$((d + 1))
done
wait
tail -qn1 "$out"/*/run.log
