#!/usr/bin/env bash
# 판 스위치(cleaner_solo의 board.py 그대로): /central/orders(주문 없음)의 run_mode를 낸다. STOP으로 시작한다
#   board.sh      # 키: r = RUN(청소 시작·이어 가기), s = STOP(goal 거둠), q = 끝
set -o pipefail
source "$(dirname "$(readlink -f "$0")")/common.sh"
[ -f "$WS/install/setup.bash" ] || die "PC 작업공간이 없다: $WS"
pcenv_fleet || die "pc_env.sh"
exec python3 "$REPO/results/2026-12-03/cleaner_solo/scripts/board.py" "$runs/board.log"
