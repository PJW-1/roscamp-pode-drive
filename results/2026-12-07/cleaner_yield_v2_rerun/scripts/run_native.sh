#!/usr/bin/env bash
# G9b 재판정(학원 1207 오후): 1단계 판 스크립트 run_yield.sh(바꾸지 않음)를 이 PC(Linux 네이티브)에서 ABBA로 한 판씩 돌린다.
# 차례 G9b가 왔을 때 flock gz.lock 안에서 부른다. 이미 있는 판 폴더는 건너뛴다(끊긴 뒤 이어 돌기).
# 같은 판 이름에서 설정 · 분석 오류(rc 1)가 두 번이면 그 칸을 멈춘다(STOP_<장면>_<칸>).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
WT=$(cd "$HERE/../../../.." && pwd)
S=$WT/results/2026-12-06/cleaner_yield_gz/scripts
A=/home/ane/ros2camp/academy_1207_pm
export BUILD_DIR=$A/ws_g9b RUNS_DIR=/home/ane/gz_runs/a1207pm/g9b DOMAIN=71 RUN_YIELD_LOCK=""
CODE_SHA=$(git -C "$WT" rev-parse HEAD)
export CODE_SHA G9B_WT=$WT G9B_SHA=$CODE_SHA GZ_GUARD=$HERE/guard.sh
R=$RUNS_DIR
mkdir -p "$R"
ORDER=(fleet8:baseline:1 fleet8:stage1:1 fleet8:stage1:2 fleet8:baseline:2 fleet8:baseline:3
       fleet8:stage1:3 fleet8:stage1:4 fleet8:baseline:4 fleet8:baseline:5 fleet8:stage1:5
       p3park:baseline:1 p3park:stage1:1 p3park:stage1:2 p3park:baseline:2 p3park:baseline:3
       p3park:stage1:3)
log() { echo "$*" | tee -a "$R/native_order.txt"; }
log "== run_native start $(date -Is) code=$CODE_SHA build=$BUILD_DIR domain=$DOMAIN"
for item in "${ORDER[@]}"; do
  IFS=: read -r sc ce i <<< "$item"
  n=${sc}_${ce}_$i
  [ -e "$R/STOP_ALL" ] && { log "STOP_ALL: $(cat "$R/STOP_ALL")"; exit 1; }
  [ -e "$R/STOP_${sc}_${ce}" ] && { log "$n: cell stopped"; continue; }
  [ -e "$R/$n" ] && { log "$n: exists, skip"; continue; }
  for try in 1 2; do
    # run_yield.sh는 아무 gz sim이나 돌면 멈춘다: 다른 세션의 gz sim이 끝날 때까지 기다린다(2 s마다, 2시간까지)
    w=0
    while pgrep -f "gz sim" > /dev/null && [ $w -lt 3600 ]; do
      [ $((w % 150)) = 0 ] && log "$n: other gz sim running ($(pgrep -af 'gz sim' | cut -c1-120 | head -1)), waiting $(date +%T)"
      sleep 2; w=$((w + 1))
    done
    bash "$S/run_yield.sh" "$sc" "$ce" 1 "$i"; rc=$?
    log "$n try $try rc=$rc $(date -Is)"
    [ -e "$R/STOP_ALL" ] && { log "STOP_ALL: $(cat "$R/STOP_ALL")"; exit 1; }
    if [ "$rc" = 1 ] && ! grep -qE "^$n attempt [0-9] rc=0 " "$R/rtf_runs.txt" 2>/dev/null; then
      [ -e "$R/$n" ] && mv "$R/$n" "$R/$n.fail_$try"
      if [ "$try" = 2 ]; then
        log "$n: same failure twice, cell stopped"; touch "$R/STOP_${sc}_${ce}"
      fi
      continue
    fi
    break
  done
done
log "== run_native end $(date -Is)"
