#!/usr/bin/env bash
# 5단계 띄우기(NAV_CTL은 명령행 값이 프로필보다 앞선다): 세 대(청소 pode2 P-1, 운반 pode1 P-2 · pode3 P-3) → 상태 → 경로 보고 (1) → bag costmap 구독. 주문 · 이동 없음
set -uo pipefail
source ~/real_1214/step5/env5.sh || exit 1
source ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/scripts/wrappers/env_rb.sh > /dev/null
bat() { ssh $1 'cd ~/pinky_pro/build/pinky_bringup/build/lib && python3 -c "from pinky_bringup.pinky_battery import Battery; b = Battery(); print(f\"{b.battery_percentage():.1f} % {b.get_voltage():.3f} V\"); b.close()"'; }
echo "== $(date +%T) 판 앞 상태"
ok=1
for h in $P2 $P1 $P3; do
  echo "$h: $(ssh $h 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT; vcgencmd measure_temp; vcgencmd get_throttled' | tr '\n' ' ') 배터리 $(bat $h)"
  pode_ps $h > /dev/null; r=$?; echo "  pode_ps $r"; [ $r = 0 ] || ok=0
done
[ $ok = 1 ] || { echo "멈춤: 스택이나 ROS 프로세스가 남은 로봇이 있다"; exit 1; }
echo "== $(date +%T) robots.sh start $TAG (PROFILE demo_1214.conf, NAV_CTL $NAV_CTL, domain $ROS_DOMAIN_ID)"
$K/robots.sh start $TAG; rc=$?
echo "== $(date +%T) robots.sh start rc $rc"
$K/robots.sh status
echo "== $(date +%T) 경로 보고 (1)"
for r in pode2 pode1 pode3; do echo "$r: $(timeout 20 ros2 topic info /$r/move_plan 2>&1 | grep -E 'Publisher count|Unknown' | tr '\n' ' ') state $(pode_state $r)"; done
echo "== $(date +%T) bag costmap 구독 줄"
for h in $P2 $P1 $P3; do echo "$h: $(ssh $h "grep -oE \"Subscribed to topic '[^']*costmap[^']*'\" ~/nav2fleet_real/logs/bag_$TAG.log | sort -u | wc -l")줄"; done
exit $rc
