#!/usr/bin/env bash
# Nav2 goal 구간을 보낸다(관제 없이 navigate_to_pose로 직접). 오늘 MPPI · RPP 판의 laps.sh와 같은 점 · 방향 · 시간 초과다
#   TAG=1202_rl_a legs.sh first      # P-1 -> A 한 구간만
#   TAG=1202_rl_a legs.sh rest 3     # lap1 B부터 3바퀴 끝까지
#   TAG=1202_rl_b legs.sh home       # P-1로 돌아간다
# A = O_OUT (0.18, 0.62), B = E-3 (0.64, 0.24), 출발 P-1 (0.12, 0.10). 한 구간이라도 SUCCEEDED가 아니면 멈춘다
set -o pipefail
TAG=${TAG:?TAG가 필요하다}
mode=${1:?usage: legs.sh first | rest LAPS | home}; laps=${2:-3}
[[ $mode == first || $mode == rest || $mode == home ]] || { echo "usage: legs.sh first | rest LAPS | home"; exit 2; }
[[ $laps =~ ^[1-9][0-9]*$ ]] || { echo "bad LAPS: $laps"; exit 2; }
source "$(dirname "$(readlink -f "$0")")/common.sh"
ax=0.18; ay=0.62; bx=0.64; by=0.24; sx=0.12; sy=0.10
log="$runs/legs_$TAG.txt"
pcenv || exit 1
quat() { python3 -c "import math; a=math.atan2($4-$2,$3-$1)/2; print(round(math.sin(a),6), round(math.cos(a),6))"; }
leg() {  # 이름 시작x 시작y 끝x 끝y
  read -r qz qw < <(quat "$2" "$3" "$4" "$5")
  [ -n "${qw:-}" ] || { echo "quaternion failed"; return 1; }
  local t0 t1 o st
  t0=$(date +%s.%N)
  o=$(timeout --foreground -s INT -k 10 120 ros2 action send_goal "/$NS/navigate_to_pose" nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $4, y: $5}, orientation: {z: $qz, w: $qw}}}}" 2>&1)
  t1=$(date +%s.%N)
  st=$(sed -n 's/.*Goal finished with status: \([A-Z_]*\).*/\1/p' <<<"$o" | tail -1)
  [ -n "$st" ] || st=$(grep -q rejected <<<"$o" && echo REJECTED || echo NO_RESULT)
  printf '%s %s %s -> (%s, %s) %.1f s %s\n' "$(date +%T)" "$TAG" "$1" "$4" "$5" "$(echo "$t1 - $t0" | bc)" "$st" | tee -a "$log"
  [ "$st" = SUCCEEDED ]
}
# home: 지금 자리에서 P-1로 가서 북쪽을 본다(주문 판을 P-1에서 시작하려고)
if [ "$mode" = home ]; then
  leg "home P-1" "$sx" 0.0 "$sx" "$sy" || { echo "멈춤: home P-1" | tee -a "$log"; exit 1; }
  exit 0
fi
if [ "$mode" = first ]; then
  echo "$(date +%F\ %T) $NS $TAG laps=$laps A=($ax, $ay) B=($bx, $by)" | tee -a "$log"
  leg "lap1 A" "$sx" "$sy" "$ax" "$ay" || { echo "멈춤: lap1 A" | tee -a "$log"; exit 1; }
  exit 0
fi
leg "lap1 B" "$ax" "$ay" "$bx" "$by" || { echo "멈춤: lap1 B" | tee -a "$log"; exit 1; }
sleep 2
for i in $(seq 2 "$laps"); do
  leg "lap$i A" "$bx" "$by" "$ax" "$ay" || { echo "멈춤: lap$i A" | tee -a "$log"; exit 1; }
  sleep 2
  leg "lap$i B" "$ax" "$ay" "$bx" "$by" || { echo "멈춤: lap$i B" | tee -a "$log"; exit 1; }
  sleep 2
done
echo "$(date +%T) $TAG 끝: $laps바퀴" | tee -a "$log"
