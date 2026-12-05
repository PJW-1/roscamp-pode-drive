#!/usr/bin/env bash
# 판 B 로봇 셋을 PC에서 ssh로 띄우고 내린다. 시작 자리는 판 b3과 같다: 청소 pode2 P-1, 운반 pode1 P-2 · pode3 P-3(북쪽)
#   robots.sh start 1203_tc_b1   # 로봇마다 bag → start.sh(DOCK_STUB=1, PEER_ROBOTS 셋) → cpu_log
#                                # 한 대씩: pode2 → pode1 → pode3. 앞 로봇의 /<ns>/state가 IDLE이 된 뒤에 다음을 켠다
#                                # (IDLE_TIMEOUT 기본 90 s 안에 IDLE이 안 되면 거기서 멈추고 0이 아닌 값으로 끝난다. 켠 로봇은 그대로 둔다)
#                                # PARALLEL=1 robots.sh start TAG 는 예전처럼 세 대를 동시에 켠다
#   robots.sh stop               # 세 대를 동시에 내린다(정지 표시 → start.sh가 띄운 것 → bag → cpu_log). 비상 정지에도 쓴다
#   robots.sh status             # 로봇마다 launch · bag · cpu_log가 도는지
# 한 대라도 실패하면(ssh 포함) 0이 아닌 값으로 끝난다. 시험: test_robots.sh
set -uo pipefail
declare -A HOST=([pode1]=192.168.0.200 [pode2]=192.168.0.201 [pode3]=192.168.0.202)
declare -A POSE=([pode1]="0.38 0.10 1.5708" [pode2]="0.12 0.10 1.5708" [pode3]="0.64 0.10 1.5708")
PEERS=pode1,pode2,pode3
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5)
ORDER=(pode2 pode1 pode3)   # 시작 자리 순서: P-1 pode2, P-2 pode1, P-3 pode3
IDLE_TIMEOUT=${IDLE_TIMEOUT:-90}
IDLE_POLL=${IDLE_POLL:-2}

# 로봇 셋에 같은 일을 동시에 시키고, 한 대라도 실패하면 1
each() {
  local ns p pids=() bad=0
  for ns in pode1 pode2 pode3; do
    ( "$@" "$ns" 2>&1 | sed "s/^/[$ns] /" ) &
    pids+=($!)
  done
  for p in "${pids[@]}"; do wait "$p" || bad=1; done
  return $bad
}

# 로봇의 /<ns>/state 문자열을 출력한다(못 읽으면 빈 문자열). 시험은 가짜 ros2로 바꾼다
get_state() {
  timeout 15 ros2 topic echo "/$1/state" --qos-reliability best_effort --once --timeout 10 2> /dev/null     | sed -n 's/^state: *//p' | head -1 | tr -d "\"' "
}

# 로봇에 정지 표시가 없다고 확인되면 1, 그 밖(표시 있음, ssh 실패, 답이 이상함)은 0.
# 표시가 있는지 모를 때(ssh 실패)도 0이라 다음 로봇을 켜지 않는다: 비상 정지 뒤에 켜는 길을 막는다
estop_set() {
  local r
  # logs 폴더를 읽고 들어갈 수 있을 때만 '표시 없음'을 믿는다(권한 문제로 test -e가 거짓이 되는 것을 CLEAR로 읽지 않는다)
  r=$("${SSH[@]}" "pinky@${HOST[$1]}" 'L=~/nav2fleet_real/logs; if test -e $L/estop.flag; then echo SET; elif test -d $L && test -r $L && test -x $L; then echo CLEAR; else echo UNKNOWN; fi' 2> /dev/null)
  [ "$r" != CLEAR ]
}

# 한 대씩 켠다. 앞 로봇이 IDLE이 된 뒤에 다음을 켜고, 시간 안에 IDLE이 안 되거나 그 사이 stop이 다녀가면 거기서 멈춘다
start_seq() {
  local ns st t0 prev=
  for ns in "${ORDER[@]}"; do
    if [ -n "$prev" ] && estop_set "$prev"; then
      echo "[$ns] $prev에 정지 표시가 있거나 확인하지 못해(stop이 다녀갔거나 ssh 실패) 남은 로봇을 켜지 않음. 켠 로봇은 그대로 두었으니 운영자가 정한다(내리려면 robots.sh stop)"; return 1
    fi
    ( start_one "$ns" 2>&1 | sed "s/^/[$ns] /" ) || { echo "[$ns] 시작 실패: 남은 로봇을 켜지 않음. 켠 로봇은 그대로 두었으니 운영자가 정한다(내리려면 robots.sh stop)"; return 1; }
    t0=$SECONDS
    while :; do
      st=$(get_state "$ns")
      [ "$st" = IDLE ] && break
      if [ $((SECONDS - t0)) -ge "$IDLE_TIMEOUT" ]; then
        echo "[$ns] ${IDLE_TIMEOUT}s 안에 IDLE이 안 됨(마지막 state: ${st:-읽지 못함}${st:+}). 남은 로봇을 켜지 않음. 이미 켠 로봇은 그대로 두었으니 운영자가 정한다(내리려면 robots.sh stop)"
        [ -z "$st" ] && echo "[$ns] state를 한 번도 읽지 못했다면 이 터미널이 SUPER=1 source tools/real_pode/pc_env.sh를 했는지, ROS_DOMAIN_ID가 로봇과 같은지 본다"
        return 1
      fi
      sleep "$IDLE_POLL"
    done
    echo "[$ns] IDLE"
    prev=$ns
  done
}

# 시작은 로봇의 시작 잠금(logs/start.gate)을 쥔 채 한다. 정지는 정지 표시(logs/estop.flag)를 먼저 남기고 이 잠금을 기다린 뒤 내린다.
# 시작은 bag 뒤 · start.sh 뒤에 표시를 보고 스스로 그만둔다. 그래서 stop이 돌아오면 그때 로봇에 닿아 있던 시작은 모두 내려가 있다.
# stop보다 늦게 로봇에 닿은 start는 새 시작으로 본다(표시를 지우고 출발한다)
start_one() {
  local ns=$1
  "${SSH[@]}" "pinky@${HOST[$ns]}" "cd ~/nav2fleet_real && mkdir -p logs || exit 1
    exec 8> logs/start.gate && flock 8 || exit 1
    rm -f logs/estop.flag
    ./bag_record.sh start $ns $TAG 8>&- || exit 1
    if [ -e logs/estop.flag ]; then echo '정지 표시가 있어 출발하지 않음'; ./bag_record.sh stop 8>&-; exit 3; fi
    DOCK_STUB=1 PEER_ROBOTS=$PEERS ./start.sh $ns ${POSE[$ns]} 8>&- || exit 1
    if [ -e logs/estop.flag ]; then echo '정지 표시가 있어 내림'; ./stop.sh 8>&-; ./bag_record.sh stop 8>&-; exit 3; fi
    nohup python3 cpu_log.py --out logs/cpu_$TAG.csv --match component_container --match pode_fsm \
      > logs/cpu_$TAG.log 2>&1 < /dev/null 8>&- &
    echo \$! > logs/cpu.pid
    echo '$ns 시작'"
}

# cpu_log는 비대화형 셸에서 SIGINT 무시를 물려받으므로 TERM으로 멈춘다.
# pid가 이 폴더에서 도는 "python3 cpu_log.py --out logs/cpu_..."일 때만 보낸다
stop_one() {
  "${SSH[@]}" "pinky@${HOST[$1]}" 'cd ~/nav2fleet_real || exit 1
    bad=0
    { mkdir -p logs && touch logs/estop.flag; } || { echo "정지 표시를 못 만듦"; bad=1; }
    # 도는 시작이 있으면 끝나기를 기다린다(시작은 표시를 보고 스스로 그만둔다). 못 잡아도 내리기는 한다
    { exec 8> logs/start.gate && flock -w 120 8; } || { echo "시작 잠금을 못 잡음"; bad=1; }
    ./stop.sh 8>&- || bad=1
    ./bag_record.sh stop 8>&- || bad=1
    p=$(cat logs/cpu.pid 2>/dev/null)
    if [[ $p =~ ^[1-9][0-9]*$ ]] && [[ $(ps -o args= -p "$p") == "python3 cpu_log.py --out logs/cpu_"* ]] \
        && [ "$(readlink "/proc/$p/cwd")" = "$(pwd -P)" ]; then
      kill -TERM "$p"
      for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$p" 2>/dev/null || break; sleep 0.5; done
      if kill -0 "$p" 2>/dev/null; then echo "cpu_log $p 안 멈춤"; bad=1; else rm -f logs/cpu.pid; fi
    else
      rm -f logs/cpu.pid
    fi
    if [ $bad = 0 ]; then echo 내림; else echo "내리기 실패"; exit 1; fi'
}

# bag은 bag_record.sh처럼 logs/bag.pid로 본다(작업 폴더와 bag 인자가 같아야 우리 녹화기)
status_one() {
  "${SSH[@]}" "pinky@${HOST[$1]}" 'cd ~/nav2fleet_real || exit 1; p=$(cat logs/launch.pid 2>/dev/null)
    c=$(cat logs/cpu.pid 2>/dev/null)
    echo "launch $([ -n "$p" ] && pgrep -g "$p" > /dev/null && echo 돎 || echo 없음)," \
      "bag $(read -r b n < logs/bag.pid 2>/dev/null && [[ $b =~ ^[1-9][0-9]*$ ]] \
        && [ "$(readlink /proc/$b/cwd)" = "$(pwd -P)" ] && tr "\0" "\n" < /proc/$b/cmdline | grep -qxF "bags/$n" \
        && echo 돎 || echo 없음)," \
      "cpu_log $([[ $c =~ ^[1-9][0-9]*$ ]] && [[ $(ps -o args= -p "$c") == "python3 cpu_log.py --out logs/cpu_"* ]] && echo 돎 || echo 없음)"'
}

case ${1:-} in
  start)
    TAG=${2:?usage: robots.sh start TAG}
    [[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
    if [ "${PARALLEL:-}" = 1 ]; then each start_one; else
      # 한 대씩 켜려면 PC에서 /<ns>/state를 읽어야 한다. ros2가 없으면 첫 로봇만 켜고 IDLE_TIMEOUT을 기다리게 되므로 켜기 전에 멈춘다
      command -v ros2 > /dev/null || { echo "ros2 명령이 없음: IDLE을 볼 수 없어 아무 로봇도 켜지 않음. SUPER=1 source tools/real_pode/pc_env.sh 한 터미널에서 친다"; exit 2; }
      start_seq
    fi ;;
  stop) each stop_one ;;
  status) each status_one ;;
  *) echo "usage: robots.sh start TAG (한 대씩, PARALLEL=1이면 동시에) | stop | status"; exit 2 ;;
esac
