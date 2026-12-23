#!/usr/bin/env bash
# 본 시험을 CPU 묶음 셋으로 나눠 한꺼번에: phase.sh 1 | 2
cd "$(dirname "$(readlink -f "$0")")"; : "${LIBS:?}" "${OUT:?}" "${WS:?}" "${FSM_SRC:?}"; mkdir -p "$OUT"
if [ "$1" = 1 ]; then
  ( for i in 1 2 3 4 5; do ./recover.sh w1_$i hang 240 97 0-3; done; python3 judge_recover.py $OUT w1_1 w1_2 w1_3 w1_4 w1_5 | tee $OUT/w1.txt ) &
  ./param_loop.sh n3_plain 0 600 98 4-7 & ./param_loop.sh n3_slow 3000 600 99 8-11 & wait
else
  ( for i in 1 2 3; do ./recover_fleet.sh w4_$i 97 0-3; done ) &
  ./recover.sh w3 normal 600 98 4-7 & ( for i in 1 2 3 4 5; do ./recover.sh w2_$i cut 65 99 8-11; done ) & wait
fi
