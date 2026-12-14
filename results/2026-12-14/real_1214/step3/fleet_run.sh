#!/usr/bin/env bash
# 3단계 관제: 주문 W · O 도킹 → 주차. 모든 로봇이 주차해 IDLE이 되면 Ctrl+C
source ~/real_1214/step3/env.sh
echo "== $(date +%T) fleet.sh TAG=$TAG (OUT ${OUT:-~/iponic_runs/transport_cleaner})"
TAG=$TAG exec $K/fleet.sh
