#!/usr/bin/env bash
# 세지 않는 시험 판 하나(가짜 응답, 비용 0): 새 빌드에서 도구가 끝까지 돌고 고장 넷이 들어가는지만 본다. trial.sh [판 이름]
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); ARM=$HERE/../agent_arm
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agenttrial3} SRC=${SRC:-$HOME/gg_build/agentgz_now/src}; mkdir -p "$GZ_OUT"
setsid bash "$ARM/guard.sh" $$ >> "$GZ_OUT/guard.log" 2>&1 < /dev/null &
/mnt/c/Windows/System32/wsl.exe -u root -e sh "$ARM/drop_cache.sh" $$ >> "$GZ_OUT/drop_cache.log" 2>&1 < /dev/null &
CMP=$(sed -n 's/^A3  *//p' "$HERE/../../2026-12-22/agent_gz/cmp_plan.txt") bash "$HERE/../../2026-12-22/agent_gz/run.sh" "${1:-TA3}" A 3 fake
rc=$?; echo "trial exit $rc $(date +%T)"; exit $rc
