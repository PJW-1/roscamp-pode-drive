#!/usr/bin/env bash
# 변형 하나를 네 판(도메인 64~67)으로 나눠 함께 돌리고 모두 끝나면 요약한다.
#   tools/fpcr_bench/run_variant.sh OUT_DIR VARIANT [FSM_PARAMS_YAML]
# 환경 변수: FPCR_INSTALL(빌드 위치), FPCR_N(기본 500), FPCR_N_ORDER(100), FPCR_N_SINGLE(30)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
OUT=$1; VARIANT=$2; FSMP=${3:-}
N=${FPCR_N:-500}
export FPCR_N_ORDER=${FPCR_N_ORDER:-100} FPCR_N_SINGLE=${FPCR_N_SINGLE:-30}
SINGLE=single; [ "$VARIANT" = V1 ] && SINGLE=""  # 단독 세트는 V0 · V2만(기준 2.6)
pids=()
FPCR_DOMAIN=64 "$HERE/run.sh" "$OUT/${VARIANT}_a" "$VARIANT" g0 "$N" $FSMP > /dev/null 2>&1 & pids+=($!)
FPCR_DOMAIN=65 "$HERE/run.sh" "$OUT/${VARIANT}_b" "$VARIANT" g1,g5 "$N" $FSMP > /dev/null 2>&1 & pids+=($!)
FPCR_DOMAIN=66 "$HERE/run.sh" "$OUT/${VARIANT}_c" "$VARIANT" g20 "$N" $FSMP > /dev/null 2>&1 & pids+=($!)
FPCR_DOMAIN=67 "$HERE/run.sh" "$OUT/${VARIANT}_d" "$VARIANT" "near,order${SINGLE:+,$SINGLE}" "$N" $FSMP \
  > /dev/null 2>&1 & pids+=($!)
trap 'kill -TERM "${pids[@]}" 2>/dev/null' INT TERM
rc=0
for p in "${pids[@]}"; do wait "$p" || rc=1; done
python3 "$HERE/analyze.py" "$OUT/${VARIANT}"_? --out "$OUT/summary_$VARIANT"
exit $rc
