#!/usr/bin/env bash
# 서 있기: 로봇(ROBOT, 기본 pode3)이 시작 자리에 선 채 끔 → 켬을 150 s씩. 움직임 없음
#   SPOT="0.38 0.10 1.5708" stand.sh   # 두 대 판(P-2, 기본). 세 대 판이면 P-3: SPOT="0.64 0.10 1.5708"
#   CELLS=on TAG=... stand.sh           # 한 칸만 다시
# 내린 직후 다시 띄우면 launch가 노드를 찾지 못한다(raw/ds_start_rest.csv). 칸 사이에 REST_S만큼 쉰다
set -uo pipefail
source "$(dirname "$0")/common.sh"
SUPER=1 pc_env || exit 1
r=${ROBOT:-pode3} TAG=${TAG:-1215_s3stand} SPOT=${SPOT:-0.38 0.10 1.5708} CELLS=${CELLS:-off on} REST_S=60
MATCH=(component_container pode_fsm lib/pinky_bringup/bringup battery_publisher robot_state_publisher
  sllidar_node cmd_watchdog lib/pode_plan_keep/plan_keep lib/pode_peer_obstacles lib/pode_aisle_first
  gst-launch "bag record" "bin/ros2 launch")  # cpu_log.py는 python3로 잡혀 감시(파이썬)와 섞이므로 뺀다
[ "$(busy $r)" = 0 ] || { say "$r에 도는 것이 있음: 시작하지 않음"; exit 1; }
say "== 서 있기 $(git -C "$KIT" rev-parse --short HEAD), 로봇 $(on $r 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp' | tr '\n' ' ')"
ds_up
cell() {  # cell <이름> <더할 스위치>
  local args= m
  for m in "${MATCH[@]}"; do args+=" --match '$m'"; done
  say "== 칸 $1 ${2:-(시연 프로필 그대로)}"
  on $r "$2 ./bag_record.sh start $r ${TAG}_$1" 2>&1 | tee -a "$LOG"
  [ "${PIPESTATUS[0]}" = 0 ] || { say "bag 시작 실패: 스택을 띄우지 않음"; return 1; }
  on $r "$2 NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1 DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh $r $SPOT" 2>&1 | tee -a "$LOG"
  [ "${PIPESTATUS[0]}" = 0 ] && wait_idle $r 180 || return 1
  camera_up $r; sleep 40
  on $r "date +%T > logs/s3_$1.start; python3 cpu_log.py --out logs/s3_$1.csv --duration 150$args" > "$RAW/cpu_$1.log" 2>&1
  for t in tf tf_static odom pose_relay bond bond_navigation; do
    echo "$1 $t $(timeout 14 ros2 topic hz "/$r/$t" --window 5000 2> /dev/null | grep 'average rate' | tail -1)" | tee -a "$RAW/hz.txt"
  done
  on $r "vcgencmd measure_temp; vcgencmd get_throttled; ps -eo pid,pcpu,args --sort=-pcpu | head -25" > "$RAW/ps_$1.txt"
  scp -q "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/logs/s3_$1.*" "$RAW/"
  say "칸 $1 끝: state '$(state $r)', csv $(wc -l < "$RAW/s3_$1.csv") 줄"
}
down() {
  on $r './stop.sh; a=$?; ./bag_record.sh stop; b=$?; echo "stop.sh $a, bag $b"; [ $a = 0 ] && [ $b = 0 ]' 2>&1 | tee -a "$LOG"
  [ "${PIPESTATUS[0]}" = 0 ] || { say "내리기 실패: 다음 칸으로 가지 않음"; return 1; }
  local n; n=$(on $r "ps -eo args | grep -cE '[-]-ros-args|[r]os2 launch|[r]os2 bag'")
  [ "$n" = 0 ] || { say "ROS 프로세스가 남음('$n'): 다음 칸으로 가지 않음"; return 1; }
}
rc=0 n=0
for c in $CELLS; do
  [ $rc = 0 ] || break
  [ $n = 0 ] || { say "다음 칸 전에 $REST_S s 쉼"; sleep $REST_S; }
  n=$((n + 1))
  cell "$c" "$([ "$c" = on ] && echo "$LEAN")" || rc=1
  down || rc=2
done
camera_down $r
mkdir -p "$D/robot"
for c in $CELLS; do scp -q -r "${SSH[@]}" "pinky@${IP[$r]}:nav2fleet_real/bags/${TAG}_$c" "$D/robot/" 2> /dev/null; done
python3 "$KIT/tools/perf/cpu_summary.py" "$RAW"/s3_*.csv | tee "$RAW/stand_summary.txt"
n=$(busy $r); [ "$n" = 0 ] || rc=2
say "== 서 있기 끝 rc $rc, 남은 프로세스 $n"
exit $rc
