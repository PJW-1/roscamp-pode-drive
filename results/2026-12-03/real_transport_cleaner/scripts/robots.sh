#!/usr/bin/env bash
# 판 B 로봇 셋을 PC에서 ssh로 띄우고 내린다. 시작 자리는 v7 주차 P-1~P-3(북쪽), 역할은 관제가 정한다
#   robots.sh start 1203_tc_b1   # 로봇마다 bag → start.sh(DOCK_STUB=1, PEER_ROBOTS 셋) → cpu_log
#   robots.sh stop               # 세 대를 동시에 내린다(start.sh가 띄운 것 → bag → cpu_log). 비상 정지에도 쓴다
#   robots.sh status             # 로봇마다 launch · bag · cpu_log가 도는지
set -uo pipefail
declare -A HOST=([pode1]=192.168.0.200 [pode2]=192.168.0.201 [pode3]=192.168.0.202)
declare -A POSE=([pode1]="0.12 0.10 1.5708" [pode2]="0.38 0.10 1.5708" [pode3]="0.64 0.10 1.5708")
PEERS=pode1,pode2,pode3
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5)
case ${1:-} in
  start)
    TAG=${2:?usage: robots.sh start TAG}
    [[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
    for ns in pode1 pode2 pode3; do
      "${SSH[@]}" "pinky@${HOST[$ns]}" "cd ~/nav2fleet_real && ./bag_record.sh start $ns $TAG \
        && DOCK_STUB=1 PEER_ROBOTS=$PEERS ./start.sh $ns ${POSE[$ns]} \
        && { nohup python3 cpu_log.py --out logs/cpu_$TAG.csv --match component_container --match pode_fsm \
               > logs/cpu_$TAG.log 2>&1 < /dev/null & echo \$! > logs/cpu.pid; } && echo '$ns 시작'" \
        2>&1 | sed "s/^/[$ns] /" &
    done
    wait ;;
  stop)
    for ns in pode1 pode2 pode3; do
      "${SSH[@]}" "pinky@${HOST[$ns]}" 'cd ~/nav2fleet_real && ./stop.sh; ./bag_record.sh stop;
        p=$(cat logs/cpu.pid 2>/dev/null) && [ -n "$p" ] && kill -INT "$p" 2>/dev/null; rm -f logs/cpu.pid; echo 내림' \
        2>&1 | sed "s/^/[$ns] /" &
    done
    wait ;;
  status)
    for ns in pode1 pode2 pode3; do
      "${SSH[@]}" "pinky@${HOST[$ns]}" 'cd ~/nav2fleet_real; p=$(cat logs/launch.pid 2>/dev/null);
        echo "launch $([ -n "$p" ] && pgrep -g "$p" > /dev/null && echo 돎 || echo 없음)," \
          "bag $(pgrep -f "ros2 bag record" > /dev/null && echo 돎 || echo 없음)," \
          "cpu_log $(c=$(cat logs/cpu.pid 2>/dev/null); [ -n "$c" ] && kill -0 "$c" 2>/dev/null && echo 돎 || echo 없음)"' \
        2>&1 | sed "s/^/[$ns] /" &
    done
    wait ;;
  *) echo "usage: robots.sh start TAG | stop | status"; exit 2 ;;
esac
