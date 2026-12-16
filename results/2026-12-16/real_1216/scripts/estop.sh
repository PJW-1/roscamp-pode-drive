#!/usr/bin/env bash
# 바로 정지: 두 로봇의 스택을 동시에 내린다(기록은 drive.sh down이 나중에 옮긴다)
export PATH=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/bin:$PATH  # pode1은 별도 폴더(bin/ssh)
export HOSTS="pode2=pinky@192.168.0.201 pode1=pinky@192.168.0.200" CLEANER=pode2
exec "$(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --show-toplevel)/tools/real_pode/transport_cleaner/robots.sh" stop
