#!/usr/bin/env bash
# 2b 준비(nav_1214b.md 2b.1): 식기 기다림 → 상태 → legs 파일 → bag → NAV_CTL=tb start.sh → IDLE · 판정 → 확인 세 줄 → 준비 표식. goal은 보내지 않는다
set -uo pipefail
source $HOME/real_1214/step1/common.sh
T=${T:-1214_tb_a3g}; D=$HOME/real_1214/step2b; RDY=$D/ready_$T
rm -f "$RDY"
down() { pode_down $P2; echo "pode_down 끝 코드 $?"; ssh $P2 'cd ~/nav2fleet_real && ./bag_record.sh stop'; }
stop() { echo "멈춤: $1. goal을 보내지 않는다(2b.3)"; down; exit "${2:-1}"; }
while :; do t=$(ssh $P2 vcgencmd measure_temp | sed 's/[^0-9.]//g'); echo "$(date +%T) pode2 온도 $t °C"
  awk -v t="$t" 'BEGIN { exit !(t != "" && t <= 65) }' && break; sleep 30; done   # 2단계와 같은 시작 온도 조건
echo "== $(date +%T) 상태 보기"
ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd get_throttled'
pode_ps $P2; ps_rc=$?; echo "pode_ps 끝 코드 $ps_rc"
$RB/tools/real_pode/kit_check.sh $P2 $SRC; kc=$?
B=$(bat); echo "배터리(판 앞): $B"
[ $ps_rc = 0 ] && [ $kc = 0 ] || { echo "멈춤: 스택이 이미 있거나(pode_ps $ps_rc) 키트가 다름(kit_check $kc)"; exit 1; }
legs_init $T || exit 1   # bag보다 먼저 만든다(bag 안 goal은 모두 이 legs 줄과 짝지어야 한다)
jlog "== START $T $(date +%H:%M:%S) TB 비교 칸: TB 2바퀴(사용자 12-14 12:27 결정, 문서 3바퀴), pode2 몸 P-1, 장애물 3개 2단계와 같은 자리, 배터리 $B" || exit 1
ssh $P2 "cd ~/nav2fleet_real && BAG_COSTMAP=1 BAG_MPPI_A3=g ./bag_record.sh start pode2 $T" || stop "bag 시작 실패"
out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && NAV_CTL=tb NAV_PLANNER=navfn ./start.sh pode2 0.12 0.10 1.5708 0.12"); rc=$?; echo "$out"
[ $rc = 0 ] || stop "start.sh rc $rc"
LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
[ -n "${LOG[pode2]}" ] || stop "start.sh 출력에 기록 경로가 없다"
pode_wait_idle pode2 180; w=$?; pode_judge pode2 $T P-1; j=$?
jlog "== CELL $T pode2 IDLE=$w JUDGE=$j" || stop "judge.log에 쓰지 못함"
[ $w = 0 ] && [ $j = 0 ] || stop "IDLE $w · 판정 $j" 2
ok=1
cp=$(timeout 15 ros2 param get /pode2/controller_server controller_plugins 2>&1 | tr -s '\n' ' '); echo "controller_plugins = $cp"
grep -q "'FollowPathMPPI_G_settle_A3_e_f_g'" <<< "$cp" && grep -q "'FollowPathMPPI_G_settle_A3_e_f_g_tb'" <<< "$cp" || { echo "다름: A3g · _tb 블록이 둘 다 있어야 한다"; ok=0; }
tbl=$(ssh $P2 "grep -m1 -o 'turn band for .*' ${LOG[pode2]}"); echo "띠 줄: $tbl"
grep -qF 'on (20.0~75.0 deg, v 0.120~0.030 m/s, shape p 2.00, ' <<< "$tbl" || { echo "다름: turn band 값"; ok=0; }
for tp in plan amcl_pose; do
  n=$(ssh $P2 "cd ~/nav2fleet_real && grep -c \"Subscribed to topic '/pode2/$tp'\" logs/bag_$T.log"); echo "bag /pode2/$tp 구독 줄 $n"
  [ "$n" = 1 ] || { echo "다름: /pode2/$tp 구독 줄이 1이 아니다"; ok=0; }; done
[ $ok = 1 ] || stop "확인 세 줄 중 다른 것이 있다" 3
echo "${LOG[pode2]}" > "$RDY"
echo "== $(date +%T) 준비 끝: goal 보낼 수 있음($RDY)"
