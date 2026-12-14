#!/usr/bin/env bash
# 6단계(도킹 판) 띄우기: 세 대(청소 pode2 P-1, 운반 pode1 P-2 · pode3 P-3) → 상태 → 경로 보고. 주문 · 이동 없음
set -uo pipefail
source ~/real_1214/step6/env6.sh || exit 1
SUPER=1 source tools/real_pode/net.sh
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null
export DOCK_FRONT=true DOCK_MODE=node ALLOW_DOCK_NODE=1 NAV_CTL=rpp CLEAN_DOCK=true   # 사용자 12-14: 주행은 RPP, 청소 로봇도 P-1 마커 도킹
TAG=${TAG:?}
echo "== $(date +%T) 판 앞 상태 (TAG $TAG, domain $ROS_DOMAIN_ID, DOCK_FRONT=$DOCK_FRONT DOCK_MODE=$DOCK_MODE NAV_CTL=$NAV_CTL)"
ok=1
for h in $P1 $P2 $P3; do
  echo "$h: $(ssh $h 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp' | tr '\n' ' ')"
  pode_ps $h > /dev/null; r=$?; echo "  pode_ps $r"; [ $r = 0 ] || ok=0
done
[ $ok = 1 ] || { echo "멈춤: 스택이나 ROS 프로세스가 남은 로봇이 있다"; exit 1; }
echo "== $(date +%T) robots.sh start $TAG"
$K/robots.sh start $TAG; rc=$?
echo "== $(date +%T) robots.sh start rc $rc"
$K/robots.sh status
echo "== $(date +%T) 경로 보고"
for r in pode2 pode1 pode3; do echo "$r: $(timeout 20 ros2 topic info /$r/move_plan 2>&1 | grep -E 'Publisher count|Unknown' | tr '\n' ' ') state $(pode_state $r)"; done
echo "== $(date +%T) 로봇 쪽 Dock 서버가 비켜났는지(dock_fsm)"
for r in pode1 pode2 pode3; do echo "$r: $(timeout 20 ros2 action list 2>/dev/null | grep "^/$r/dock" | tr '\n' ' ')"; done
exit $rc
