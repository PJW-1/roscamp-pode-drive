#!/usr/bin/env bash
# 세 조건을 한 묶음으로 동시에, CPU 자리를 돌아가며: batch.sh <첫 묶음> <끝 묶음>
cd "$(dirname "$(readlink -f "$0")")"; : "${LIBS:?}" "${OUT:?}"; mkdir -p "$OUT"; gcc -O2 -shared -fPIC -o $OUT/evslow.so evslow.c -ldl
[ -f $OUT/runs.csv ] || echo "cond,run,cpu,hung,dead,first_s,removed,lib,dir,back" > $OUT/runs.csv; cpus=(0-3 4-7 8-11); c=(S0 S1 B0)
for n in $(seq $1 $2); do for k in 0 1 2; do ./one.sh ${c[k]} $n ${cpus[$(((k+n)%3))]} $((94+k)) 2>/dev/null & done; wait; done
echo 끝
