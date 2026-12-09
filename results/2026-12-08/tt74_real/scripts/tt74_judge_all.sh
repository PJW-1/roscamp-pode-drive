#!/usr/bin/env bash
# TT-74 판정 한 번에: 판 TAG마다 tt74_analyze.py로 JSON을 만들고 tt74_judge.py로 판정한다(기준 7절 P4).
#   source /opt/ros/jazzy/setup.bash
#   tt74_judge_all.sh --r1 1208_r1_A1 1208_r1_B1 1208_r1_B2 1208_r1_A2 [--r2 1209_r2_A1 1209_r2_B1 1209_r2_B2 1209_r2_A2]
# 스택 이름은 TAG 끝(_A1 · _B1 · _B2 · _A2, 뒤에 _r · _r2처럼 붙은 다시 돌기 표시는 뗀다)에서 읽는다.
# 판 폴더는 이 스크립트의 위 폴더(results/2026-12-08/tt74_real). DIR=<폴더>로 바꾼다. 결과: <폴더>/analysis/
set -uo pipefail
here=$(dirname "$(readlink -f "$0")")
DIR=${DIR:-$(dirname "$here")}
NS=${NS:-/pode2}
scene=
r1=(); r2=()
for a in "$@"; do
  case $a in
    --r1) scene=r1 ;;
    --r2) scene=r2 ;;
    *) [[ $a =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $a"; exit 2; }
       case $scene in r1) r1+=("$a") ;; r2) r2+=("$a") ;; *) echo "TAG before --r1/--r2: $a"; exit 2 ;; esac ;;
  esac
done
[ ${#r1[@]} -gt 0 ] || { echo "usage: tt74_judge_all.sh --r1 TAG... [--r2 TAG...]"; exit 2; }
stack_of() { sed -nE 's/.*_(A1|B1|B2|A2)(_r[0-9]*)?$/\1/p' <<<"$1"; }
out="$DIR/analysis"
mkdir -p "$out"
j1=(); j2=()
for t in "${r1[@]}"; do
  s=$(stack_of "$t"); [ -n "$s" ] || { echo "스택 이름을 TAG에서 읽지 못했다: $t"; exit 2; }
  python3 "$here/tt74_analyze.py" r1 --stack "$s" --tag "$t" --dir "$DIR" --ns "$NS" --out "$out/$t.json" || exit 1
  j1+=("$out/$t.json")
done
for t in "${r2[@]}"; do
  s=$(stack_of "$t"); [ -n "$s" ] || { echo "스택 이름을 TAG에서 읽지 못했다: $t"; exit 2; }
  python3 "$here/tt74_analyze.py" r2 --stack "$s" --tag "$t" --dir "$DIR" --ns "$NS" --out "$out/$t.json" || exit 1
  j2+=("$out/$t.json")
done
python3 "$here/tt74_judge.py" --r1 "${j1[@]}" ${j2[@]:+--r2 "${j2[@]}"} --out "$out/verdict.json" --md "$out/verdict.md"
