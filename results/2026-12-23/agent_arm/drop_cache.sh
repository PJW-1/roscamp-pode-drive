#!/bin/sh
# root로. drop_cache.sh <turns.sh의 PID>: 비교 판이 도는 동안 60 s마다 WSL 페이지 캐시를 비운다(12-18의 agent_gz/drop_cache.sh와 같은 일). 캐시만 버린다
echo "start $(date +%T)"
while kill -0 "$1" 2>/dev/null; do
  ! pgrep -f "agent_gz/run.sh" > /dev/null || { sync; echo 1 > /proc/sys/vm/drop_caches; echo "$(date +%T) $(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)"; }
  sleep 60
done
