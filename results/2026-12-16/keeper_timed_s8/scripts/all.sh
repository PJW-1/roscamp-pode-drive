#!/usr/bin/env bash
# 칸 셋 × 달림 다섯 × 요청 늦춤 다섯: all.sh <out 폴더> <pode3 bag> <pc bag>. 늦춤 다섯을 도메인 74 ~ 78에서 같이 돌린다
set -u
here=$(dirname "$(readlink -f "$0")"); bad=0
for d in 1 2 3 4 5; do
  for c in ga na ref; do
    pids=(); i=0
    for p in 0.0 0.2 0.4 0.6 0.8; do
      "$here/one.sh" $c $d $p $((74 + i)) "$1" "$2" "$3" & pids+=($!); i=$((i + 1))
    done
    f=0; for q in "${pids[@]}"; do wait "$q" || f=1; done
    bad=$((bad + f)); [ $bad -lt 2 ] || { echo "실패가 두 번: 멈춤"; exit 1; }
  done
done
echo "끝"
