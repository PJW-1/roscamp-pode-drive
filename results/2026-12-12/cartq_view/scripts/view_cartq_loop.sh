#!/bin/bash
# 첫 판(rs1211_view)은 맴돎이 나오지 않았다(back to E-1이 통과). 3회차처럼 back_nav to clean_start가 되풀이될 때까지
# 같은 조건으로 최대 3판 더 돈다. 판마다 판 폴더를 따로 써서 같은 항목 두 판 멈춤(STOP_cartq_new)이 끼지 않게 한다.
SP=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
for i in 2 3 4; do
  D=$HOME/gz_runs/rs1211_view$i
  T=$(mktemp --suffix=.sh)
  sed "s#RUNS_DIR=\$HOME/gz_runs/rs1211_view #RUNS_DIR=$D #" $SP/view_cartq.sh > $T
  grep -q "RUNS_DIR=$D " $T || { echo "sed failed for $i"; exit 2; }
  echo "$(date +%T) attempt $i start $D"
  bash $T > $HOME/gz_runs/rs1211_view${i}_launch.log 2>&1
  n=$(grep -c "back_nav to clean_start" $D/cartq_new_1/fleet_record.jsonl 2>/dev/null)
  echo "$(date +%T) attempt $i end rc=$? back_nav_to_clean_start=$n end=$(grep -o '"end_why": "[a-z_]*"' $D/cartq_new_1/fleet_check.json 2>/dev/null)"
  [ "${n:-0}" -ge 3 ] && { echo "REPRODUCED in attempt $i"; exit 0; }
done
echo "NOT REPRODUCED in attempts 2-4"
