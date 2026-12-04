#!/usr/bin/env bash
# 기록에서 구간을 뽑고(segments.csv) 표와 맞춤값을 낸다(tables.md). ROS 불필요.
# 12-03 판 B의 기록 두 개는 브랜치 exp/real-transport-cleaner-2026-12-03에만 있다. 먼저 꺼내 둔다:
#   git show origin/exp/real-transport-cleaner-2026-12-03:results/2026-12-03/real_transport_cleaner/runs/fleet_1203_tc_b3.jsonl > $EXT/tc_b3.jsonl
#   (b2도 같은 방식)
# 사용: EXT=<꺼낸 폴더> bash run.sh   (저장소 루트에서)
set -eu
HERE=results/2026-12-05/eta_speed_model
EXT=${EXT:?EXT 폴더(tc_b2.jsonl, tc_b3.jsonl)를 정해 줘}
python3 $HERE/segments.py \
  results/2026-11-23/runs/1123_ds_on.jsonl=11-23,ds_on \
  results/2026-11-23/runs/1123_pode2_ds_on.jsonl=11-23,pode2_ds_on \
  results/2026-11-23/runs/1123_ds_off.jsonl=11-23,ds_off \
  results/2026-11-23/runs/1123_ds_off2.jsonl=11-23,ds_off2 \
  results/2026-11-26/probe/fleet_express.jsonl=11-26,express \
  results/2026-11-26/probe/fleet_run1.jsonl=11-26,run1 \
  results/2026-11-26/probe/fleet_run2.jsonl=11-26,run2 \
  results/2026-12-02/turn_stall/real_check/runs/fleet_1202_ts_order.jsonl=12-02,ts_order \
  results/2026-12-03/cleaner_solo/runs/fleet_1203_clean_r1.jsonl=12-03,clean_r1 \
  "$EXT/tc_b2.jsonl=12-03,tc_b2" "$EXT/tc_b3.jsonl=12-03,tc_b3" \
  --out $HERE/segments.csv
python3 $HERE/fit.py $HERE/segments.csv --out $HERE
