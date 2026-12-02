#!/usr/bin/env bash
# Nav2 goal 왕복(관제 없이 navigate_to_pose로 직접):  laps.sh pode2 1202_mppi 5
# 한 바퀴 = A로 갔다가 B로. 기본 A = O_OUT (0.18, 0.62), B = E-3 (0.64, 0.24) (진열대 서쪽 넓은 곳의 Nav2 goal 이음)
# 시간 초과면 INT로 끝내 CLI가 goal을 취소하게 한다. 출발점 기본 P-1 (0.12, 0.10)
# 다르게: A_X=.. A_Y=.. B_X=.. B_Y=.. START_X=.. START_Y=.. laps.sh ...   한 구간이라도 SUCCEEDED가 아니면 멈춘다
set -o pipefail
robot=${1:?usage: laps.sh ROBOT TAG LAPS}; tag=${2:?usage: laps.sh ROBOT TAG LAPS}; laps=${3:?usage: laps.sh ROBOT TAG LAPS}
ax=${A_X:-0.18}; ay=${A_Y:-0.62}; bx=${B_X:-0.64}; by=${B_Y:-0.24}; sx=${START_X:-0.12}; sy=${START_Y:-0.10}
for v in "$ax" "$ay" "$bx" "$by" "$sx" "$sy"; do [[ $v =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || { echo "bad coordinate: $v"; exit 2; }; done
here=$(dirname "$(readlink -f "$0")")
log="$(dirname "$here")/runs/legs_$tag.txt"
SUPER=1 source "$HOME/ros2camp/podedrive_ws/src/roscamp-pode-drive/tools/real_pode/pc_env.sh" || exit 1

# 도착 방향 = 가는 방향
quat() { python3 -c "import math; a=math.atan2($4-$2,$3-$1)/2; print(round(math.sin(a),6), round(math.cos(a),6))"; }
leg() {  # 이름 시작x 시작y 끝x 끝y
  read -r qz qw < <(quat "$2" "$3" "$4" "$5")
  [ -n "${qw:-}" ] || { echo "quaternion failed"; return 1; }
  local t0 t1 out st
  t0=$(date +%s.%N)
  out=$(timeout --foreground -s INT -k 10 120 "${ROS2:-ros2}" action send_goal "/$robot/navigate_to_pose" nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $4, y: $5}, orientation: {z: $qz, w: $qw}}}}" 2>&1)
  t1=$(date +%s.%N)
  st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<<"$out" | tail -1)
  [ -n "$st" ] || st=$(grep -q rejected <<<"$out" && echo REJECTED || echo NO_RESULT)
  printf '%s %s %s -> (%s, %s) %.1f s %s\n' "$(date +%T)" "$tag" "$1" "$4" "$5" "$(echo "$t1 - $t0" | bc)" "$st" | tee -a "$log"
  [ "$st" = SUCCEEDED ]
}

echo "$(date +%F\ %T) $robot $tag laps=$laps A=($ax, $ay) B=($bx, $by)" | tee -a "$log"
px=$sx; py=$sy  # 첫 구간은 출발점에서 A로
for i in $(seq "$laps"); do
  leg "lap$i A" "$px" "$py" "$ax" "$ay" || { echo "멈춤: lap$i A" | tee -a "$log"; exit 1; }
  sleep 2
  leg "lap$i B" "$ax" "$ay" "$bx" "$by" || { echo "멈춤: lap$i B" | tee -a "$log"; exit 1; }
  sleep 2
  px=$bx; py=$by
done
echo "$(date +%T) $tag 끝: $laps바퀴" | tee -a "$log"
