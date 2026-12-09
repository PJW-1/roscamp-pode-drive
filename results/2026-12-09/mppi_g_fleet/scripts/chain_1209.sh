#!/usr/bin/env bash
# 12-09 함대 G 판 사슬: 무거운 작업 잠금과 Gazebo 잠금을 한 번 쥐고 fleet8 → d2를 ABBA 10판씩 돈다(CRITERIA.md 3절).
# 장면 사이에 잠금이 풀리지 않게 바깥에서 쥐고, run_g.sh에는 안쪽 잠금 파일(판 폴더 안)을 준다.
# fleet8이 조기 종료(4)나 세 번 버림(3)으로 끝나도 d2는 돈다. 설정 · 분석 오류(1, 2)면 멈춘다.
# 사용: bash chain_1209.sh   (RUNS_DIR, DOMAIN, BUILD_DIR는 run_g.sh 기본값)
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
R=${RUNS_DIR:-/home/ane/gz_runs/mppi_g_fleet_2026-12-09}
mkdir -p "$R" || exit 1
ORDER=(g1 rpp1 rpp2 g2 g3 rpp3 rpp4 g4 g5 rpp5)
log() { echo "$(date -Is) $*" | tee -a "$R/chain.log"; }

exec 8>>/home/ane/ros2camp/.heavy_run.lock 9>>/home/ane/ros2camp/academy_1207_pm/gz.lock || exit 1
flock -n 8 || { log "waiting for the heavy-run lock"; flock 8; }
flock -n 9 || { log "waiting for the Gazebo lock"; flock 9; }
log "locks held by chain $$"
export HEAVY_LOCK=$R/inner_heavy.lock GZ_LOCK=$R/inner_gz.lock
for scene in fleet8 d2; do
  log "start $scene: ${ORDER[*]}"
  bash "$HERE/run_g.sh" "$scene" "${ORDER[@]}" 8>&- 9>&-
  rc=$?
  log "end $scene rc=$rc"
  case $rc in
    0|3|4) ;;
    *) log "stopping the chain (rc=$rc)"; exit "$rc" ;;
  esac
done
log "chain done, locks released"
