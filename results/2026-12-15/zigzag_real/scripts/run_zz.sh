#!/usr/bin/env bash
# 지그재그 실물 판(12-15, pode2 한 대, A3g + 통로 먼저). 기준 ../README.md
#   run_zz.sh up TAG      # bag 켬 → aisle_first stall_s를 잠깐 1e9로(우회 끔) → start.sh(P-1 자세) → IDLE → 원본 되돌림 → A3g 선택
#   run_zz.sh leg TAG N   # (로봇을 P-1에 둔 뒤) initialpose P-1 → 고정 길 E-1 → A3g O_IN → [판정] A3g M_E. 우회 끔(aisle_first 노드 내림)
#   run_zz.sh down TAG    # bag 끔 → stop.sh → 남은 ROS 프로세스 정리 → bag · launch 로그 가져오기
# 다리 보내기는 회전 시험 도구(../../rotation/scripts/rot_leg.py)를 그대로 쓴다.
set -uo pipefail
CMD=${1:-} TAG=${2:-}
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { sed -n 2,6p "$0"; exit 2; }
R=pinky@192.168.0.201
NS=pode2
BLK=FollowPathMPPI_G_settle_A3_e_f_g
SX=0.49 SY=0.625 SYAW=1.9199 SYAW_DEG=0   # O_IN. 스택 띄울 때 자세는 110°, 판에서 들르는 방향은 0°(동쪽, 통로 쪽)
PX=0.12 PY=0.10 PYAW=1.5708   # P-1(주차 칸, 북쪽을 봄). 판은 여기서 출발
GX=1.645 GY=0.55 GYAW=0        # M_E
here=$(dirname "$(readlink -f "$0")")
REPO=$(cd "$here/../../../.." && pwd)
LEG=$REPO/results/2026-12-15/rotation/scripts/rot_leg.py
# 우회 끔(사용자 12-15): aisle_first 노드는 stall_s를 시작할 때만 읽는다(실행 중 바꾸는 콜백 없음). 노드를 내리면
# real_pode.launch.py가 스택 전체를 내린다(12-15 17:52 실제로 내려감). 그래서 로봇 설치본 기본값을 띄우는 동안만 1e9로 둔다
AF=nav2fleet_ws/install/pode_aisle_first/lib/python3.12/site-packages/pode_aisle_first/node.py
AF_MD5=a8944174468c1503e54c4eed8eec5202
restore_af() { rs "[ -f /tmp/zz1215_node.py ] && cp -p /tmp/zz1215_node.py ~/$AF && rm /tmp/zz1215_node.py; md5sum ~/$AF | cut -c1-32" ; }
runs=$here/../runs
mkdir -p "$runs" "$here/../robot"
log=$runs/run_$TAG.log
legs=$runs/legs_$TAG.csv
say() { echo "$(date +%T) $*" | tee -a "$log"; }
SSH=(-o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
rs() { ssh "${SSH[@]}" "$R" "cd ~/nav2fleet_real || exit 1; $1"; }
SUPER=1 source "$REPO/tools/real_pode/pc_env.sh" > /dev/null || { echo "pc_env.sh failed"; exit 1; }
[ "${ROS_DOMAIN_ID:-}" = 6 ] || { echo "domain ${ROS_DOMAIN_ID:-unset}, want 6"; exit 1; }
leg() { python3 "$LEG" --ns "$NS" --csv "$legs" "$@" 2>&1 | tee -a "$log"; return "${PIPESTATUS[0]}"; }

case $CMD in
  up)
    say "== 올림 $TAG: $NS NAV_CTL=a3g AISLE_FIRST=1(stall_s 1e9, 우회 끔) NO_JSP=1, 자리 P-1 ($PX, $PY, 90°), 커밋 $(git -C "$REPO" rev-parse --short HEAD)"
    say "로봇 온도 $(rs 'vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"
    n=$(rs 'ps -eo args= | grep -cE "[r]os2 launch|[c]omponent_container|[p]ode_fsm"')
    [ "$n" = 0 ] || { say "멈춤: 로봇에 스택이 돈다($n)"; exit 1; }
    rs "BAG_MPPI_A3=g SUPER=1 ./bag_record.sh start $NS $TAG" 2>&1 | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: bag 시작 실패"; exit 1; }
    sleep 3
    m=$(rs "md5sum ~/$AF | cut -c1-32")
    [ "$m" = "$AF_MD5" ] || { say "멈춤: aisle_first 설치본 md5가 배포 값과 다르다($m)"; exit 1; }
    rs "cp -p ~/$AF /tmp/zz1215_node.py && sed -i 's/declare(\"stall_s\", 5.0)/declare(\"stall_s\", 1.0e9)/' ~/$AF && grep -c 'stall_s\", 1.0e9' ~/$AF" | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: stall_s 바꾸기 실패"; restore_af | tee -a "$log"; exit 1; }
    rs "NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 ./start.sh $NS $PX $PY $PYAW" 2>&1 | tee -a "$log"
    [ "${PIPESTATUS[0]}" = 0 ] || { say "멈춤: start.sh 실패"; restore_af | tee -a "$log"; exit 1; }
    say "Nav2가 뜨기를 기다린다(최대 180 s)"
    ok=0; end=$((SECONDS + 180))
    while [ $SECONDS -lt $end ]; do
      st=$(timeout 8 ros2 topic echo "/$NS/state" --once --qos-reliability best_effort --field state 2> /dev/null | head -1)
      rs 'grep -q -E "Failed to load|process has died" "$(ls -t logs/launch_*.log | head -1)"' && { say "멈춤: launch 로그에 실패 줄"; restore_af | tee -a "$log"; exit 1; }
      [ "$st" = IDLE ] && { ok=1; break; }
      sleep 4
    done
    [ $ok = 1 ] || { say "멈춤: 180 s 안에 IDLE이 아님(${st:-없음})"; restore_af | tee -a "$log"; exit 1; }
    say "IDLE"
    rules=$(rs 'grep -h "aisle_first: Rules" "$(ls -t logs/launch_*.log | head -1)" | tail -1')
    say "aisle_first 설치본 되돌림 md5 $(restore_af)"
    [ "$(rs "md5sum ~/$AF | cut -c1-32")" = "$AF_MD5" ] || { say "멈춤: aisle_first 원본 되돌림 실패"; exit 1; }
    say "$rules"
    case $rules in *"stall_s=1000000000.0"*) ;; *) say "멈춤: 뜬 aisle_first의 stall_s가 1e9가 아니다(우회가 켜질 수 있음)"; exit 1 ;; esac
    say "배터리 $(timeout 10 ros2 topic echo "/$NS/battery/percent" --once --field data 2>&1 | head -1) % (기록만)"
    leg select "$BLK" || { say "멈춤: controller_selector"; exit 1; }
    say "올림 끝"
    ;;
  leg)
    N=${3:-}
    [[ $N =~ ^[0-9]+$ ]] || { echo "leg needs run number"; exit 2; }
    say "== 판 $N: initialpose P-1"
    qz=$(python3 -c "import math;print(math.sin($PYAW/2))") qw=$(python3 -c "import math;print(math.cos($PYAW/2))")
    timeout 15 ros2 topic pub --once -w 1 "/$NS/initialpose" geometry_msgs/msg/PoseWithCovarianceStamped \
      "{header: {frame_id: map}, pose: {pose: {position: {x: $PX, y: $PY}, orientation: {z: $qz, w: $qw}},
        covariance: [0.0025,0,0,0,0,0, 0,0.0025,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.0076]}}" \
      > /dev/null 2>&1 || { say "멈춤: initialpose 보내기 실패"; exit 1; }
    sleep 3
    pose=$(python3 "$LEG" --ns "$NS" pose 2>/dev/null | tail -1)
    say "시작 자세(tf x y yaw): $pose"
    python3 -c "import sys,math;x,y,t=map(float,sys.argv[1:4]);sys.exit(0 if math.hypot(x-$PX,y-$PY)<=0.10 and abs(math.remainder(t-$PYAW,2*math.pi))<=math.radians(20) else 1)" $pose \
      || { say "멈춤: 시작 자세가 P-1에서 0.10 m · 20° 밖(AMCL이 initialpose를 받지 않음)"; exit 1; }
    # 우회 끔(사용자 12-15): 뜬 aisle_first가 stall_s 1e9이고, 층을 켠 적(detour on)이 없어야 한다(층은 launch에서 꺼진 채)
    af=$(rs 'f=$(ls -t logs/launch_*.log | head -1) && test -r "$f" && { grep -h "aisle_first: Rules" "$f" | tail -1; grep -c "aisle_first: detour on" "$f"; true; }') \
      || { say "멈춤: aisle_first 상태를 읽지 못함"; exit 1; }
    case $af in *"stall_s=1000000000.0"*) ;; *) say "멈춤: aisle_first stall_s가 1e9가 아니다"; exit 1 ;; esac
    [ "$(echo "$af" | tail -1)" = 0 ] || { say "멈춤: 전역 장애물 층이 켜진 적이 있다(detour on)"; exit 1; }
    t0=$(date +%s.%N); r=$(ssh "${SSH[@]}" "$R" 'date +%s.%N'); t1=$(date +%s.%N)
    clk=$(python3 -c "import sys;r,a,b=map(float,sys.argv[1:4]);print(round(r-(a+b)/2,3), '왕복', round(b-a,3))" "$r" "$t0" "$t1" 2>/dev/null) \
      || { say "멈춤: 시계 차이를 재지 못함"; exit 1; }
    say "시계 차이(로봇 − PC, s): $clk"
    # 1) P-1 → E-1 고정 길(pode_fsm처럼 RPP FollowPath) 2) A3g Nav2 goal O_IN 3) [판정] A3g Nav2 goal M_E
    leg --name "${TAG}_r${N}_e1" follow "$PX,$PY;0.12,0.24" 90 --checker free_heading_goal_checker \
      || { say "멈춤: P-1 → E-1 실패"; exit 1; }
    leg select "$BLK" > /dev/null
    leg --timeout 90 --name "${TAG}_r${N}_oin" nav "$SX" "$SY" "$SYAW_DEG" || { say "멈춤: O_IN 다리 실패"; exit 1; }
    sleep 2
    say "O_IN 자세(tf): $(python3 "$LEG" --ns "$NS" pose 2>/dev/null | tail -1)"
    leg --timeout 90 --name "${TAG}_r$N" nav "$GX" "$GY" "$GYAW" || say "판 $N 다리(O_IN → M_E) 실패(기록, 로봇은 멈춘 자리에 둔다)"
    say "판 $N 끝 자세(tf): $(python3 "$LEG" --ns "$NS" pose 2>/dev/null | tail -1)"
    ;;
  down)
    say "== 내림 $TAG"
    rs './bag_record.sh stop' 2>&1 | tee -a "$log"
    rs './stop.sh' 2>&1 | tee -a "$log"
    sleep 2
    # stop.sh 뒤에 남은 ROS 프로세스(--ros-args · ros2 launch가 붙은 것만)는 pid로 내린다. 시스템 서비스는 건드리지 않는다
    left=$(ssh "${SSH[@]}" "$R" 'bash -s' <<'EOS'
ps -eo pid=,args= | grep -E -- "--ros-args|ros2 launch" | grep -vE "grep|bash -s|bash -c|sshd" | awk '{print $1}' | tr '\n' ' '
EOS
)
    if [ -n "${left// /}" ]; then
      say "stop.sh 뒤 남음: $left → TERM, 5 s 뒤 KILL"
      rs "kill -TERM $left 2>/dev/null; sleep 5; kill -KILL $left 2>/dev/null; true"
    fi
    say "로봇 ROS 프로세스: $(rs 'ps -eo args= | grep -cE -- "[-]-ros-args|[r]os2 launch"')"
    name=$(rs "ls -t logs/launch_*.log | head -1")
    scp -q "${SSH[@]}" "$R:nav2fleet_real/$name" "$here/../robot/launch_$TAG.log"
    scp -rq "${SSH[@]}" "$R:nav2fleet_real/bags/$TAG" "$here/../robot/" && say "bag 가져옴: robot/$TAG"
    scp -q "${SSH[@]}" "$R:nav2fleet_real/logs/bag_$TAG.log" "$here/../robot/" 2>/dev/null
    say "== 끝 $TAG"
    ;;
  *) sed -n 2,6p "$0"; exit 2 ;;
esac
