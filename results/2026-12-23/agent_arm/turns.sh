#!/usr/bin/env bash
# arm.sh를 메모리 부족에 대비해 돈다: AGENT_ENV_DIR=<.env 폴더> turns.sh [판 이름 ...]
#   판이 도는 동안 WSL 페이지 캐시를 비우고(drop_cache.sh), 이 셸이 통째로 죽으면 남은 판의 프로그램을 멈춘다(guard.sh)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentcmp2}; mkdir -p "$GZ_OUT"
setsid bash "$HERE/guard.sh" $$ >> "$GZ_OUT/guard.log" 2>&1 < /dev/null &
/mnt/c/Windows/System32/wsl.exe -u root -e sh "$HERE/drop_cache.sh" $$ >> "$GZ_OUT/drop_cache.log" 2>&1 < /dev/null &
bash "$HERE/arm.sh" "$@"; rc=$?
echo "TURNS EXIT $rc $(date +%T)"; exit $rc
