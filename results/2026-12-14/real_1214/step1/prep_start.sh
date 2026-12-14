#!/usr/bin/env bash
# 1단계 준비 2 + bag + start.sh(RPP) + IDLE · 판정 + 파라미터 세 줄 + 시작 때 costmap · 지도 찍기. goal은 보내지 않는다
set -uo pipefail
source $HOME/real_1214/step1/common.sh
T=1214_rpp_lap
echo "== $(date +%T) 준비 2: 상태 보기"
ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled'
pode_ps $P2; ps_rc=$?; echo "pode_ps 끝 코드 $ps_rc"
$RB/tools/real_pode/kit_check.sh $P2 $SRC; kc=$?
echo "배터리(판 앞): $(bat)"
[ $ps_rc = 0 ] && [ $kc = 0 ] || { echo "멈춤: 스택이 이미 있거나(pode_ps $ps_rc) 키트가 다름(kit_check $kc)"; exit 1; }
jlog "== START $T $(date +%H:%M:%S) RPP 한 바퀴(배포 확인), pode2 몸 P-1, 로봇 소스 $(ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')" || exit 1
ssh $P2 "cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 $T" || { echo "멈춤: bag 시작 실패"; exit 1; }
out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
echo "${LOG[pode2]}" > $S1/launch_log_path
pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?; jlog "== CELL $T pode2 IDLE=$w JUDGE=$j"
for q in "controller_server controller_plugins" "planner_server GridBased.plugin" "local_costmap/local_costmap inflation_layer.inflation_radius"; do
  set -- $q; echo "$2 = $(timeout 15 ros2 param get /pode2/$1 $2 2>&1 | tr -s '\n' ' ')"; done | tee $S1/params_$T.txt
echo "== $(date +%T) bag costmap 구독 줄"
ssh $P2 "grep -oE \"Subscribed to topic '[^']*costmap[^']*'\" ~/nav2fleet_real/logs/bag_$T.log | sort -u"
echo "== $(date +%T) 시작 때 전역 costmap · 지도 찍기(장애물 기록용)"
timeout 20 ros2 topic echo --once /pode2/global_costmap/costmap > $S1/start_global_costmap.yaml 2>&1; echo "costmap $(wc -c < $S1/start_global_costmap.yaml) B"
timeout 20 ros2 topic echo --once --qos-durability transient_local /pode2/map > $S1/start_map.yaml 2>&1; echo "map $(wc -c < $S1/start_map.yaml) B"
[ $w = 0 ] && [ $j = 0 ] || { echo "멈춤: IDLE $w · 판정 $j. goal을 보내지 않는다"; exit 2; }
echo "== $(date +%T) 준비 끝: goal 보낼 수 있음"
