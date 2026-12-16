#!/usr/bin/env bash
# 판 전 IMU 점검을 두 로봇에서 한 번씩(pode1은 ~/ifp_1216 안의 키트로). 스택이 내려가 있을 때 친다. 결과는 ../real_1216/raw/run.log에도 남는다
# 주행 · Nav2는 켜지 않는다. IMU가 없거나 안 나오는 로봇은 까닭만 남고 판은 IMU 없이 돈다
set -uo pipefail
source "$(dirname "$(readlink -f "$0")")/../real_1216/scripts/common.sh"
for r in $ROBOTS; do n=$(busy "$r"); [ "$n" = 0 ] || { say "$r에 도는 것이 있음('$n'): 점검하지 않음"; exit 1; }; done
HOSTS=; for r in $ROBOTS; do HOSTS+="$r=pinky@${IP[$r]} "; done
HOSTS=$HOSTS "$K/robots.sh" imu-check 2>&1 | tee -a "$LOG"; exit "${PIPESTATUS[0]}"
