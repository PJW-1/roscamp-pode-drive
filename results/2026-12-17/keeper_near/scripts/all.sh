#!/usr/bin/env bash
# 달림 × 늦춤마다 끔 · 켬을 나란히 돌린다: all.sh <out 폴더> <푼 bag 폴더>. 한 번에 세 쌍, 도메인 74 ~ 79
# 이미 있는 판은 건너뛴다. 못 쓰는 판(judge.py bad)을 지우고 다시 부르면 그 판만 다시 돈다
set -u
here=$(dirname "$(readlink -f "$0")"); export here out=$1 bags=$2
pair() {  # <달림> <늦춤>: 빈 자리(0 ~ 2)를 잡아 두 칸을 같이 돌린다
  local s fd c rc=0 p=()
  for s in 0 1 2; do exec {fd}> "$out/.slot$s"; flock -n $fd && break; exec {fd}>&-; done
  for c in off on; do
    [ -e "$out/${c}_$1_p${2/./}.json" ] || { "$here/one.sh" $c "$1" "$2" $((74 + 2 * s + ${#c} % 2)) "$out" "$bags" & p+=($!); }
  done
  for s in "${p[@]}"; do wait "$s" || rc=1; done
  return $rc
}
export -f pair; mkdir -p "$out"
(cd "$here" && python3 -c 'from drives import *; [print(d, p) for d in DRIVES for p in PHASES]') \
  | xargs -P 3 -L 1 bash -c 'pair "$@"' _; rc=$?
rm -f "$out"/.slot*; echo "끝 rc $rc"; exit $rc
