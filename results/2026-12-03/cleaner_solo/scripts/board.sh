#!/usr/bin/env bash
# 판 스위치: /central/orders(OrderBoard, 주문 없음)의 run_mode를 낸다. STOP으로 시작한다
#   board.sh      # 키: r = RUN(청소 시작·이어 가기), s = STOP(goal 거둠), q = 끝
set -o pipefail
source "$(dirname "$(readlink -f "$0")")/common.sh"
pcenv || die "pc_env.sh"
exec python3 "$here/board.py" "$runs/board.log"
