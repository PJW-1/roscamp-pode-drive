#!/usr/bin/env bash
# 12-05 오후 켬 판의 p_loop 접촉을 하나씩 풀어 본다(읽기만, tools/nav_bench/people_contacts.py)
WT=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
python3 "$WT/tools/nav_bench/people_contacts.py" --config "$WT/tools/nav_bench/people_stop.yaml" \
  --legs "$HOME/gz_runs/people_hold_on/legs" --scenario p_loop \
  > "$WT/results/2026-12-06/people_stop_v3_prep/people_hold_on_p_loop_contacts.tsv"
echo "rc=$?"
