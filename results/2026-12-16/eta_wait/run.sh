#!/usr/bin/env bash
# 관제 코드 뿌리: S = 판 커밋을 git archive로 푼 폴더(eta_mppi2/runs.md 1절), W = 12-14의 분리 작업 폴더
set -euo pipefail
cd "$(dirname "$0")/../../.."
S=${S:-~/ros2camp/eta_src} W=${W:-~/ros2camp/wt}
E=results/2026-12-14/eta_mppi D=results/2026-12-16/eta_mppi2 G=results/2026-12-11/eta_rpp/run_s1212eta1/runs O=results/2026-12-16/eta_wait
python3 $O/replay_wait.py --json $O/result.json \
  --run s3=$E/inputs/s3/fleet_record.jsonl.gz@$W/eta-src-39ef --run s5_a3g=$E/inputs/s5_a3g/fleet_record.jsonl.gz@$W/eta-src-470f \
  --run s7_a3g=$E/inputs/s7_a3g/fleet_record.jsonl.gz@$W/eta-src-d2c7 --run s5_rpp2=$E/inputs/s5_rpp2/fleet_record.jsonl.gz@$W/eta-src-470f \
  --run s8=results/2026-12-14/real_s8_integrated/fleet/fleet_1214_s8_run1.jsonl@$S/cc2f23fdd --run s3drive2=$D/inputs/s3drive2/fleet_record.jsonl.gz@$S/509f8603e \
  --run na3=$D/inputs/cut/na3.jsonl.gz@$S/8fa6877a0 --run na4=$D/inputs/cut/na4.jsonl.gz@$S/0bb503055 \
  --run na5=$D/inputs/cut/na5.jsonl.gz@$S/9d27ed3b3 --run na6=$D/inputs/cut/na6.jsonl.gz@$S/1cf2cd13d \
  --run gz1=$G/1/fleet_record.jsonl.gz@$S/8c94b2d0e --run gz2=$G/2/fleet_record.jsonl.gz@$S/8c94b2d0e --run gz3=$G/3/fleet_record.jsonl.gz@$S/8c94b2d0e > $O/table.md
