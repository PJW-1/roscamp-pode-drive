#!/usr/bin/env bash
# 판 B 로봇 셋을 PC에서 ssh로 띄우고 내린다. 시작 자리는 판 b3과 같다: 청소 pode2 P-1, 운반 pode1 P-2 · pode3 P-3(북쪽)
#   robots.sh start 1203_tc_b1   # 로봇마다 bag → start.sh(DOCK_STUB=1, PEER_ROBOTS 셋) → cpu_log
#   robots.sh stop               # 세 대를 동시에 내린다(정지 표시 → start.sh가 띄운 것 → bag → cpu_log). 비상 정지에도 쓴다
#   robots.sh status             # 로봇마다 launch · bag · cpu_log가 도는지
# 한 대라도 실패하면(ssh 포함) 0이 아닌 값으로 끝난다. 시험: test_robots.sh
set -uo pipefail
declare -A HOST=([pode1]=192.168.0.200 [pode2]=192.168.0.201 [pode3]=192.168.0.202)
declare -A POSE=([pode1]="0.38 0.10 1.5708" [pode2]="0.12 0.10 1.5708" [pode3]="0.64 0.10 1.5708")
PEERS=pode1,pode2,pode3
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5)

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

# 정지 표시(logs/estop.flag)가 bag을 기다리는 사이나 start.sh 뒤에 생기면 출발하지 않고 스스로 내린다
start_one() {
  local ns=$1
  "${SSH[@]}" "pinky@${HOST[$ns]}" "cd ~/nav2fleet_real || exit 1
    rm -f logs/estop.flag
    ./bag_record.sh start $ns $TAG || exit 1
    if [ -e logs/estop.flag ]; then echo '정지 표시가 있어 출발하지 않음'; ./bag_record.sh stop; exit 3; fi
    DOCK_STUB=1 PEER_ROBOTS=$PEERS ./start.sh $ns ${POSE[$ns]} || exit 1
    if [ -e logs/estop.flag ]; then echo '정지 표시가 있어 내림'; ./stop.sh; ./bag_record.sh stop; exit 3; fi
    nohup python3 cpu_log.py --out logs/cpu_$TAG.csv --match component_container --match pode_fsm \
      > logs/cpu_$TAG.log 2>&1 < /dev/null &
    echo \$! > logs/cpu.pid
    echo '$ns 시작'"
}

# cpu_log는 비대화형 셸에서 SIGINT 무시를 물려받으므로 TERM으로 멈춘다. pid 파일이 cpu_log를 가리킬 때만 보낸다
stop_one() {
  "${SSH[@]}" "pinky@${HOST[$1]}" 'cd ~/nav2fleet_real || exit 1
    touch logs/estop.flag; bad=0
    ./stop.sh || bad=1
    ./bag_record.sh stop || bad=1
    p=$(cat logs/cpu.pid 2>/dev/null)
    if [[ $p =~ ^[1-9][0-9]*$ ]] && ps -o args= -p "$p" | grep -q "cpu_log\.py"; then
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
      "cpu_log $([[ $c =~ ^[1-9][0-9]*$ ]] && ps -o args= -p "$c" | grep -q "cpu_log\.py" && echo 돎 || echo 없음)"'
}

case ${1:-} in
  start)
    TAG=${2:?usage: robots.sh start TAG}
    [[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
    each start_one ;;
  stop) each stop_one ;;
  status) each status_one ;;
  *) echo "usage: robots.sh start TAG | stop | status"; exit 2 ;;
esac
