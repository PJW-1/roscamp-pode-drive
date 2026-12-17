#!/usr/bin/env bash
# D29 e0 본 판(기준 ../README.md 2절). 사용: run_e0.sh [번호...] (기본 1 2 3 4 5). 개발 확인은 CA_RUNS를 따로 주고 번호 9로.
# 판은 빌드 사본의 판 도구 run_ca.sh가 하나씩 돌린다(판마다 무거운 작업 잠금, 다른 Gazebo 기다림, 메모리 1500 MB 멈춤).
# 무효 판은 <판>_invN으로 옮기고 같은 번호로 다시 돈다. 같은 까닭의 무효 · 도구 실패 두 번, 또는 접촉 두 판이면 멈춘다.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
B=${B:-$HOME/gg_build/clean-edge-1217}
export CA_INSTALL=$B/install CA_RUNS=${CA_RUNS:-$HOME/gz_runs/clean_edge_1217} W6_ENV=$HERE/env.sh
export CA_EDGE_GAP=0.045 CA_EDGE_END=0.075 CA_WHEEL=real CA_JUDGE_MODE=edge
unset CA_DETOUR_HALF CA_PATH_CHECK CA_GUI CA_LOCK_WAIT_S HEAVY_LOCK DRY_RUN
KIT=$B/src/results/2026-12-13/clean_avoid
DOMAIN=88
mkdir -p "$CA_RUNS"
say() { echo "$(date -Is) $*" | tee -a "$CA_RUNS/batch.log"; }
[ -f "$B/SHA" ] || { say "no finished build in $B"; exit 1; }
say "batch start build $(cat "$B/SHA") runs ${*:-1 2 3 4 5}"
declare -A FAILS=()
contacts=0
[ $# -gt 0 ] || set -- 1 2 3 4 5
for n in "$@"; do
  out=$CA_RUNS/e0_$n
  [ ! -e "$out" ] || { say "e0 $n: $out exists, not overwriting"; exit 1; }
  while :; do
    say "e0 $n start"
    bash "$KIT/run_ca.sh" e0 "$n" "$DOMAIN" > "$CA_RUNS/e0_$n.out" 2>&1; rc=$?
    line=$(python3 "$HERE/row.py" "$out"); kind=${line%% *}
    say "e0 $n rc=$rc $line"
    grep "left in domain" "$out/run_meta.txt" 2>/dev/null && { say "leftover processes: stop"; exit 1; }
    case $kind in
      ok) break ;;
      contact) contacts=$((contacts + 1)); [ "$contacts" -lt 2 ] || { say "contact in two runs: batch stops"; exit 4; }; break ;;
    esac
    FAILS[$kind]=$(( ${FAILS[$kind]:-0} + 1 ))
    [ "${FAILS[$kind]}" -lt 2 ] || { say "same failure twice ($kind): batch stops"; exit 1; }
    k=1; while [ -e "${out}_inv$k" ]; do k=$((k + 1)); done
    [ ! -e "$out" ] || mv "$out" "${out}_inv$k"
  done
done
say "batch done"
