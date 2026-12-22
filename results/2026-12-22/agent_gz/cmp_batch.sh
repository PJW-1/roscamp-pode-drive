#!/usr/bin/env bash
# 새 비교 판(README.md 7절)의 한 칸 6판을 차례로: cmp_batch.sh <rule|agent> [판 이름 ...]   기본 A1 B1 A2 B2 A3 B3
# 판마다 넣을 고장은 cmp_plan.txt("A1 P1 P4"처럼 한 줄씩)에서 읽는다. 룰 판 이름 앞에 R, 에이전트 판 앞에 G를 붙인다
# 무효면 b · c를 붙여 두 번까지 다시 돈다. 같은 까닭의 무효가 두 번 잇달아 나오면 멈춘다. 접촉으로는 멈추지 않는다(판 전체 접촉은 두 칸을 견주는 값이다)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentcmp}
ARM=$1; shift
case $ARM in rule) P=R ;; agent) P=G ;; *) echo "usage: cmp_batch.sh <rule|agent> [names]"; exit 2 ;; esac
last=
for base in ${*:-A1 B1 A2 B2 A3 B3}; do
  CMP=$(sed -n "s/^$base  *//p" "$HERE/cmp_plan.txt"); [ -n "$CMP" ] || { echo "no plan for $base in cmp_plan.txt"; exit 2; }
  for again in "" b c; do
    name=$P$base$again
    CMP=$CMP bash "$HERE/run.sh" "$name" "${base:0:1}" "${base:1:1}" "$ARM" || { echo "$name: run.sh failed"; exit 1; }
    said=$(python3 "$HERE/compare.py" --why "$GZ_OUT" "$name") || said="the judge failed"; echo "== $name ${said:-ok} $(date +%T)"
    [ -n "$said" ] || { last=; break; }
    said=$(echo "$said" | sed 's/[-0-9.][-0-9.]*/#/g')  # 숫자를 지워 같은 까닭끼리 같게
    [ "$said" != "$last" ] || { echo "same invalid reason twice in a row: stopped"; exit 0; }
    last=$said; [ "$again" != c ] || { echo "invalid three times: stopped"; exit 0; }
  done
  sleep 20  # 다른 창의 작업이 먼저 잠금을 잡을 틈
done
echo "batch done $(date +%T)"
