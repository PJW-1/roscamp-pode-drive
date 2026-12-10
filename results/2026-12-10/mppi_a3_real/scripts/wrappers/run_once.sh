#!/usr/bin/env bash
source "$(dirname "$0")/env_rb.sh"
A3=$WT/mppi-a3-real-1210; V=f
export WAIT_GO=0 BAG_COSTMAP=1 BLOCKS=1 RVIZ=0 ORDER=abba TEMP_MAX=78 START=O_OUT
T=1210_navfn_a3${V}_once
while :; do t=$(ssh $P2 vcgencmd measure_temp | sed 's/[^0-9.]//g'); echo "$(date +%T) pode2 온도 $t °C"; awk -v t="$t" 'BEGIN { exit !(t != "" && t <= 65) }' && break; sleep 30; done
jlog "== START a3_$T $(date +%H:%M:%S) 판정 판 한 번 더: O_OUT에서 띄움(G11 판정 못 함), MPPI(A3f) 1묶음 → RPP 1묶음, 온도 문턱 78 °C, 장애물 3개 그대로, 로봇 소스 $(ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
export RUN_ID=$(date +%s%N); TAG=$T MPPI_A3=$V CELLS=navfn $A3/results/2026-12-10/mppi_a3_real/scripts/run_a3.sh; echo "== A3_RUN_END rc=$? RUN_ID=$RUN_ID TAG=$T"
R3=$A3/results/2026-12-10/mppi_a3_real/runs
mine() { [ -s "$1" ] && [ "$(cut -d' ' -f1 "$1")" = "${RUN_ID:?}" ]; }
L=navfn
if mine $R3/launch_${T}_$L.txt; then
  F=$(cut -d' ' -f2- $R3/launch_${T}_$L.txt); echo "$F"
  python3 $RB/tools/real_pode/start_judge.py "$F" --ns pode2 --slot P-1 | tee -a $OUT/judge.log; j=${PIPESTATUS[0]}
  i=1; mine $R3/idle_${T}_$L.txt && i=0
  jlog "== CELL a3_${T}_$L pode2 IDLE=$i JUDGE=$j"
  jlog "NOTE a3_${T}_$L: O_OUT에서 띄운 판이라 위 G11(P-1 기준)은 판정에 쓰지 않는다. G12만 센다"
else echo "판 $T: launch 표식 없음. $R3/run_$T.log를 본다"; fi
echo "== 판 끝"
