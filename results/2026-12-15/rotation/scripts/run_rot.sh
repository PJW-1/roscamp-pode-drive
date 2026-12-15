#!/usr/bin/env bash
# 회전 넘김 시험(12-15) 판 하나: pode3 A3g 블록의 두 값만 칸 값으로 바꿔 띄우고, 다리를 돌린 뒤 내린다.
#   run_rot.sh CELL SCENE TAG X Y YAW_DEG
#   CELL: A(0.4 × 1.0) | B(0.2 × 0.6) | C(0.4 × 0.6)   (angular_disengage_threshold × rotate_to_heading_angular_vel)
#   SCENE: first(P-3에서: 고정 길 E-3 → 2 s → [판정] A3g Q2 → RPP E-3)
#          turn(E-3에서: [판정] A3g Q2 → RPP E-3)
#          oexit(O 도킹 자세에서: [판정] 고정 길 O → O_OUT(RPP) + A3g Q2 → RPP E-3)
#   X Y YAW_DEG: 띄울 때 지도 위 자리(AMCL 시작)
# 값은 실행 중 param set으로 바꾸지 않는다(Nav2 1.3.12 RotationShim이 angular_disengage_threshold를 실행 중에 받지 않음).
# 로봇 배포 사본의 nav_ctl_blocks.yaml A3g 블록 두 줄만 바꿔 start.sh로 띄우고, IDLE이 되면 바로 원본으로 되돌린다(md5 확인).
# 끝(실패 · Ctrl+C 포함): 원본 되돌림 → bag 끔 → stop.sh → 남은 것 pid로 정리 → bag · launch 로그 가져오기.
set -uo pipefail
[ $# -eq 6 ] || { sed -n 2,12p "$0"; exit 2; }
CELL=$1 SCENE=$2 TAG=$3 SX=$4 SY=$5 SYAW=$6
case $CELL in A) DIS=0.4 VEL=1.0 ;; B) DIS=0.2 VEL=0.6 ;; C) DIS=0.4 VEL=0.6 ;; *) echo "bad CELL"; exit 2 ;; esac
case $SCENE in first|turn|oexit) ;; *) echo "bad SCENE"; exit 2 ;; esac
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG"; exit 2; }
R=pinky@192.168.0.202
NS=pode3
BLK=FollowPathMPPI_G_settle_A3_e_f_g
RPP=FollowPathGoal
here=$(dirname "$(readlink -f "$0")")
REPO=$(cd "$here/../../../.." && pwd)
runs=$here/../runs
mkdir -p "$runs" "$here/../robot"
log=$runs/run_$TAG.log
legs=$runs/legs_$TAG.csv
[ -e "$log" ] && { echo "already ran: $log"; exit 2; }
say() { echo "$(date +%T) $*" | tee -a "$log"; }
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
rs() { ssh "${SSH[@]}" "$R" "cd ~/nav2fleet_real || exit 1; $1"; }
SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" > /dev/null || { echo "pc_env.sh failed"; exit 1; }
[ "${ROS_DOMAIN_ID:-}" = 6 ] || { echo "domain ${ROS_DOMAIN_ID:-unset}, want 6"; exit 1; }
leg() { python3 "$here/rot_leg.py" --ns "$NS" --csv "$legs" "$@" 2>&1 | tee -a "$log"; return "${PIPESTATUS[0]}"; }

started=0
finish() {
  trap - EXIT INT TERM
  say "== 내림"
  rs 'python3 - restore' < "$here/robot_patch.py" 2>&1 | tee -a "$log"
  if [ $started = 1 ]; then
    python3 "$here/rot_leg.py" --ns "$NS" pose 2>/dev/null | tail -1 > "$runs/end_pose_$TAG.txt"
    say "끝 자세(AMCL x y yaw): $(cat "$runs/end_pose_$TAG.txt")"
    rs './bag_record.sh stop' 2>&1 | tee -a "$log"
    rs './stop.sh' 2>&1 | tee -a "$log"
    sleep 2
    # stop.sh 뒤에 남은 ROS 프로세스는 pid로 내린다(이름 패턴으로 죽이지 않는다)
    left=$(ssh "${SSH[@]}" "$R" 'bash -s' <<'EOS'
ps -eo pid=,args= | grep -E "ros2|nav2|pode_|_node|component_container|joint_state|robot_state|sllidar|bringup|battery" \
  | grep -vE "grep|bash -s|bash -c|sshd" | awk '{print $1}' | tr '\n' ' '
EOS
)
    if [ -n "${left// /}" ]; then
      say "stop.sh 뒤 남음: $left → TERM, 5 s 뒤 KILL"
      rs "kill -TERM $left 2>/dev/null; sleep 5; kill -KILL $left 2>/dev/null; true"
    fi
    say "로봇 ROS 프로세스: $(rs 'ps -eo args= | grep -cE "[r]os2|[n]av2|[p]ode_|[c]omponent_container|[s]llidar"')"
    rs "ls -t logs/launch_*.log | head -1" > "$runs/launch_name_$TAG.txt"
    scp -q "${SSH[@]}" "$R:nav2fleet_real/$(cat "$runs/launch_name_$TAG.txt")" "$here/../robot/launch_$TAG.log"
    scp -rq "${SSH[@]}" "$R:nav2fleet_real/bags/$TAG" "$here/../robot/" && say "bag 가져옴: robot/$TAG"
    scp -q "${SSH[@]}" "$R:nav2fleet_real/logs/bag_$TAG.log" "$here/../robot/" 2>/dev/null
  fi
  say "== 끝 $TAG"
}
trap finish EXIT
trap 'say "Ctrl+C"; exit 130' INT TERM

say "== 시작 $TAG: 칸 $CELL($BLK angular_disengage_threshold $DIS · rotate_to_heading_angular_vel $VEL), 장면 $SCENE, 시작 자리 ($SX, $SY, $SYAW°)"
say "로봇 온도 $(rs 'vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"
n=$(rs 'ps -eo args= | grep -cE "[r]os2 launch|[c]omponent_container|[p]ode_fsm"')
[ "$n" = 0 ] || { say "멈춤: 로봇에 스택이 돈다($n)"; exit 1; }
rs "python3 - patch $DIS $VEL" < "$here/robot_patch.py" 2>&1 | tee -a "$log"
[ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: 값 바꾸기 실패"; exit 1; }
started=1
rs "BAG_MPPI_A3=g SUPER=1 ./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$log"
sleep 3
yaw=$(python3 -c "import math;print(round(math.radians($SYAW),4))")
rs "NAV_CTL=a3g ./start.sh $NS $SX $SY $yaw" 2>&1 | tee -a "$log"
[ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: start.sh 실패"; exit 1; }
say "Nav2가 뜨기를 기다린다(최대 180 s)"
ok=0; end=$((SECONDS + 180))
while [ $SECONDS -lt $end ]; do
  st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
  rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && { say "멈춤: launch 로그에 실패 줄"; exit 1; }
  [ "$st" = IDLE ] && { ok=1; break; }
  sleep 4
done
[ $ok = 1 ] || { say "멈춤: 180 s 안에 IDLE이 아님(${st:-없음})"; exit 1; }
say "IDLE"
rs 'python3 - restore' < "$here/robot_patch.py" 2>&1 | tee -a "$log"
[ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: 원본 되돌림 실패"; exit 1; }
# 뜬 값 확인: 바꾼 둘은 칸 값, 나머지는 그대로
bad=0
for kv in "angular_disengage_threshold=$DIS" "rotate_to_heading_angular_vel=$VEL" "angular_dist_threshold=0.5" \
          "max_angular_accel=3.2" "rotate_to_goal_heading=True" "forward_sampling_distance=0.15"; do
  k=${kv%%=*} want=${kv#*=}
  got=$(timeout 15 ros2 param get "/$NS/controller_server" "$BLK.$k" 2>&1 | sed -n 's/.*value is: //p')
  say "param $BLK.$k = ${got:-?} (기대 $want)"
  python3 -c "import sys;a,b=sys.argv[1:];sys.exit(0 if (a==b or (a.replace('.','',1).isdigit() and abs(float(a)-float(b))<1e-9)) else 1)" "${got:-x}" "$want" || bad=1
done
[ $bad = 0 ] || { say "멈춤: 뜬 값이 칸 값과 다르다"; exit 1; }
say "배터리 $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1) % (기록만)"
leg select "$BLK" || { say "멈춤: controller_selector"; exit 1; }

case $SCENE in
  first)
    leg --name "${TAG}_to_e3" follow "0.64,0.10;0.64,0.24" 90 --checker free_heading_goal_checker || say "자리 다리 실패(기록)"
    sleep 2
    leg --name "${TAG}_q2" nav 1.66 0.15 0 || say "판정 다리 실패(기록)" ;;
  turn)
    leg --name "${TAG}_q2" nav 1.66 0.15 0 || say "판정 다리 실패(기록)" ;;
  oexit)
    leg --name "${TAG}_oexit" follow "0.213,0.887;0.2,0.854;0.2,0.64" -90 --checker free_heading_goal_checker \
      || say "판정 다리(O 출발) 실패(기록)"
    leg --name "${TAG}_q2" nav 1.66 0.15 0 || say "판정 다리 실패(기록)" ;;
esac
sleep 3
leg select "$RPP" > /dev/null
leg --name "${TAG}_back" nav 0.64 0.24 90 || say "돌아오기 실패(기록)"
sleep 3
say "판 다리 끝"
