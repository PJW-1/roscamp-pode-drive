#!/usr/bin/env bash
# V2 다시 돌리기(관제 트랙이 말할 때): V2 네 묶음(도메인 64~67) + 같은 시각에 V0 단독 30번(도메인 68, V0 install).
# 저장소 뿌리에서: bash results/2026-12-03/fpcr_bench/restart_v2.sh
set -u
cd "$(dirname "$(readlink -f "$0")")/../../.."
R=results/2026-12-03/fpcr_bench/full
P=results/2026-12-03/fpcr_bench
echo "start $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $P/restart_v2.log
FPCR_INSTALL=$HOME/gg_build/fpcr-bench-v2/install tools/fpcr_bench/run_variant.sh $R V2 $P/v2_fsm.yaml \
  > $P/V2_variant.out 2>&1 &
v2=$!
FPCR_DOMAIN=68 tools/fpcr_bench/run.sh $R/V0p_single V0 single 30 > $P/V0p_single.out 2>&1 &
v0=$!
wait $v0 $v2
echo "end $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $P/restart_v2.log
# 2.6 견주기: 원래 V0(V0_?)와 V2, 같은 부하의 V0 단독(V0p_single)과 V2
python3 tools/fpcr_bench/analyze.py $R/V0_? $R/V2_? --out $R/summary_V0_V2 > /dev/null
python3 tools/fpcr_bench/analyze.py $R/V0p_single $R/V2_? --out $R/summary_V0p_V2 > /dev/null
echo "analyzed $(date -Is)" >> $P/restart_v2.log
