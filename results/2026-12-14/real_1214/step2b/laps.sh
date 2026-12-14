#!/usr/bin/env bash
# 2b 두 바퀴(사용자 12-14 12:27: 칸마다 2번): 자리 잡기(RPP) → TB로 O_OUT → E-3 → Q2 → E-3 → O_OUT 두 번 → RPP로 P-1.
# prep.sh가 남긴 준비 표식이 있어야 돈다. SUCCEEDED가 아니면 goal을 더 보내지 않고 내린다(2b.3)
set -uo pipefail
source $HOME/real_1214/step1/common.sh
T=${T:-1214_tb_a3g}; D=$HOME/real_1214/step2b; RDY=$D/ready_$T
[ -s "$RDY" ] || { echo "멈춤: 준비 표식 $RDY가 없다(prep.sh가 끝까지 통과하지 않음)"; exit 1; }
down() { pode_down $P2; echo "pode_down 끝 코드 $?"; ssh $P2 'cd ~/nav2fleet_real && ./bag_record.sh stop'; }
rm -f "$RDY"   # 한 번만 돈다
LEGS=$A3D/runs/legs_$T.csv; GT=$T; GI=0
[ -f "$LEGS" ] && [ "$(wc -l < "$LEGS")" = 1 ] || { echo "멈춤: $LEGS가 없거나 머리 줄 말고 다른 줄이 있다. 내린다"; down; exit 1; }
st=$(pode_state pode2)
ssh $P2 "pgrep -f 'ros2 bag record -o [^ ]*bags/$T -s ' > /dev/null" && bg=1 || bg=0   # 이 칸의 bag 녹화기만
[ "$st" = IDLE ] && [ $bg = 1 ] || { echo "멈춤: 준비 뒤 상태가 바뀌었다(state '$st', bag 녹화 $bg). 내린다"; down; exit 1; }
PLN=navfn
sel() { timeout 20 ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local --qos-reliability reliable \
  /pode2/controller_selector std_msgs/msg/String "{data: $1}" > /dev/null || return 1; sleep 2; CTL=$1 CELL=$2; echo "$(date +%T) 고름: $1"; }
lap() { g 0.64 0.24 0.707107 0.707107 trip O_OUT E-3 &&
  g 1.66 0.15 0.0 1.0 cart E-3 Q2 &&
  g 0.64 0.24 0.707107 0.707107 return Q2 E-3 &&
  g 0.18 0.62 0.941000 0.338407 trip E-3 O_OUT; }
echo "== $(date +%T) 2b 시작"
sel FollowPathGoal place && g 0.18 0.62 0.665348 0.746533 place P-1 O_OUT &&
sel FollowPathMPPI_G_settle_A3_e_f_g_tb tb_navfn && echo "-- 1바퀴" && lap && echo "-- 2바퀴" && lap &&
sel FollowPathGoal place && g 0.12 0.10 0.707107 0.707107 place O_OUT P-1
rc=$?
jlog "== LEGS $T rc=$rc $(date +%H:%M:%S) legs $LEGS"
[ $rc = 0 ] && echo "== $(date +%T) 두 바퀴 끝: 내린다" || echo "!!! 멈춤: SUCCEEDED가 아닌 줄이 있어 goal을 더 보내지 않았다. 내린다"
down
for tp in plan amcl_pose; do echo "bag /pode2/$tp 구독 줄(판 뒤) $(ssh $P2 "cd ~/nav2fleet_real && grep -c \"Subscribed to topic '/pode2/$tp'\" logs/bag_$T.log")"; done
echo "배터리(판 뒤): $(bat)"; ssh $P2 'vcgencmd measure_temp; vcgencmd get_throttled'
exit $rc
