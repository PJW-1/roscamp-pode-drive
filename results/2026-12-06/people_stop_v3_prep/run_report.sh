#!/usr/bin/env bash
# 12-05 오후 판 기록(읽기만)에 12-06 지표(people_report.py, resume_last_s · turn_s)를 다시 돌린다.
# 사용(WSL): bash results/2026-12-06/people_stop_v3_prep/run_report.sh
WT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
OUT=$WT/results/2026-12-06/people_stop_v3_prep
for run in people_hold_on people_hold_off; do
  python3 "$WT/tools/nav_bench/people_report.py" --config "$WT/tools/nav_bench/people_stop.yaml" \
    --legs "$HOME/gz_runs/$run/legs" --out "$OUT/${run}_people.csv" > "$OUT/${run}_people_report.txt"
  echo "$run rc=$?"
done
