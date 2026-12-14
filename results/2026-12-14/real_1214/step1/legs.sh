#!/usr/bin/env bash
# 1단계 한 바퀴(P-1 → O_OUT → E-3 → Q2 → E-3 → O_OUT → P-1). 한 줄이라도 SUCCEEDED가 아니면 다음 goal을 보내지 않고 멈춘다
set -uo pipefail
source $HOME/real_1214/step1/common.sh
T=1214_rpp_lap
legs_init $T || exit 1
CELL=rpp_navfn PLN=navfn CTL=FollowPathGoal
echo "== $(date +%T) 한 바퀴 시작"
gp 0.18 0.62 0.665348 0.746533 place P-1 O_OUT &&
g 0.64 0.24 0.707107 0.707107 trip O_OUT E-3 &&
g 1.66 0.15 0.0 1.0 cart E-3 Q2 &&
g 0.64 0.24 0.707107 0.707107 return Q2 E-3 &&
g 0.18 0.62 0.941000 0.338407 trip E-3 O_OUT &&
gp 0.12 0.10 0.707107 0.707107 place O_OUT P-1
rc=$?
jlog "== LEGS $T rc=$rc $(date +%H:%M:%S) legs $LEGS"
if [ $rc != 0 ]; then echo "!!! 멈춤: SUCCEEDED가 아닌 줄이 있어 goal을 더 보내지 않았다. 스택 · bag은 그대로"; exit 1; fi
echo "== $(date +%T) 한 바퀴 끝: 내린다"
pode_down $P2; echo "pode_down 끝 코드 $?"
echo "배터리(판 뒤): $(bat)"; ssh $P2 'vcgencmd measure_temp; vcgencmd get_throttled'
