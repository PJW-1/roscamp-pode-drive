#!/usr/bin/env bash
# 8단계(통합 판) 로봇 띄우기: 세 대(청소 pode2 P-1, 운반 pode1 P-2 · pode3 P-3) → 상태 → 경로 보고. 주문 · 이동 없음
set -uo pipefail
source ~/real_1214/step8/env8.sh || exit 1
SUPER=1 source tools/real_pode/net.sh
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null
TAG=${TAG:?}
echo "== $(date +%T) 판 앞 상태 (TAG $TAG, domain $ROS_DOMAIN_ID, NAV_CTL=$NAV_CTL DOCK_FRONT=$DOCK_FRONT DOCK_MODE=$DOCK_MODE CLEAN_DOCK=$CLEAN_DOCK CLEAN_MAX_LAPS=$CLEAN_MAX_LAPS BAG_COSTMAP=$BAG_COSTMAP)"
[ "$NAV_CTL" = a3g ] || { echo "멈춤: NAV_CTL=$NAV_CTL (a3g여야 한다)"; exit 1; }
ok=1
for h in $P1 $P2 $P3; do
  echo "$h: $(ssh $h 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ')"
  pode_ps $h > /dev/null; r=$?; echo "  pode_ps $r"; [ $r = 0 ] || ok=0
done
[ $ok = 1 ] || { echo "멈춤: 스택이나 ROS 프로세스가 남은 로봇이 있다"; exit 1; }
echo "== $(date +%T) robots.sh start $TAG"
$K/robots.sh start $TAG; rc=$?
echo "== $(date +%T) robots.sh start rc $rc"
$K/robots.sh status
exit $rc
