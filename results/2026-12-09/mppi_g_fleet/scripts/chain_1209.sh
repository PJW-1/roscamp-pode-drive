#!/usr/bin/env bash
# 12-09 함대 G 판 사슬: 무거운 작업 잠금과 Gazebo 잠금을 한 번 쥐고 fleet8 → d2를 ABBA 10판씩 돈다(CRITERIA.md 3절).
# 장면 사이에 잠금이 풀리지 않게 바깥에서 쥐고, run_g.sh에는 안쪽 잠금 파일(판 폴더 안)을 준다.
# fleet8이 조기 종료(4)나 세 번 버림(3)으로 끝나도 d2는 돈다. 설정 · 분석 오류(1, 2)면 멈춘다.
# 사용: bash chain_1209.sh [기다릴 PID]   (RUNS_DIR, DOMAIN, BUILD_DIR는 run_g.sh 기본값)
#   기다릴 PID: 앞 차례 묶음(예: 다른 세션의 Gazebo 묶음 스크립트)이 끝날 때까지 잠금을 넘보지 않는다
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
R=${RUNS_DIR:-/home/ane/gz_runs/mppi_g_fleet_2026-12-09}
mkdir -p "$R" || exit 1
ORDER=(g1 rpp1 rpp2 g2 g3 rpp3 rpp4 g4 g5 rpp5)
log() { echo "$(date -Is) $*" | tee -a "$R/chain.log"; }

if [ -n "${1:-}" ]; then
  log "waiting for pid $1 to end before taking the locks: $(ps -o args= -p "$1" | cut -c1-80)"
  while [ -e "/proc/$1" ]; do sleep 20; done  # kill -0은 신호 권한이 없으면 살아 있어도 실패한다
fi
exec 8>>/home/ane/ros2camp/.heavy_run.lock 9>>/home/ane/ros2camp/academy_1207_pm/gz.lock || exit 1
# 둘 다 한 번에 얻을 때만 쥔다. 하나만 얻으면 놓고 기다린다(기다리는 동안 남의 헤드리스 작업을 막지 않게)
said=""
while :; do
  if flock -n 8; then
    flock -n 9 && break
    flock -u 8
  fi
  [ -n "$said" ] || { log "waiting for both locks (heavy-run, Gazebo), holding neither"; said=1; }
  sleep 20
done
log "locks held by chain $$"
# 앞 차례의 gz sim이 잠금을 놓은 뒤 아직 내려가는 중이면 2분까지 기다린다(run_g.sh는 떠 있으면 시작하지 않는다)
for _ in $(seq 1 24); do pgrep -f '^gz sim( |$)' > /dev/null || break; sleep 5; done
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
