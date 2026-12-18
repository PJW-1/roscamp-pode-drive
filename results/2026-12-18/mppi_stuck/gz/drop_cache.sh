#!/bin/sh
# root로: run.sh p_3이 도는 동안에만 60 s마다 WSL 페이지 캐시를 비운다(Windows 메모리 부족으로 셸이 멈춘 일, README 4절). 캐시만 버린다
for i in $(seq 60); do pgrep -f "run.sh p_3" > /dev/null && break; sleep 5; done
while pgrep -f "run.sh p_3" > /dev/null; do sync; echo 1 > /proc/sys/vm/drop_caches; sleep 60; done
echo "drop_cache done $(date +%T)"
