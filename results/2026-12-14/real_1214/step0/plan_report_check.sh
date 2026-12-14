#!/usr/bin/env bash
# 0단계 경로 보고 (1): pode2 · pode3 스택만 띄우고(주문 · 이동 없음, fleet.sh 안 띄움) /<r>/move_plan 알리는 쪽 수를 본다
# 키트는 PC용 브랜치 fix/kit-two-robots-1214(로봇 둘), PC 빌드는 C worktree
set -uo pipefail
TAG=${TAG:-1214_s0_plan}
cd ~/ros2camp/wt/c-1214-pc || exit 1
export NAV2FLEET_WS_SETUP=$HOME/ros2camp/wt/c-1214/install/setup.bash
SUPER=1 source tools/real_pode/pc_env.sh || exit 1
export HOSTS="pode2=pinky@192.168.0.201 pode3=pinky@192.168.0.202" CLEANER=pode2
K=tools/real_pode/transport_cleaner
echo "== $(date +%T) robots.sh start $TAG (PROFILE demo_1214.conf, domain $ROS_DOMAIN_ID)"
PROFILE=$K/demo_1214.conf $K/robots.sh start $TAG; rc=$?
echo "== $(date +%T) robots.sh start rc $rc"
$K/robots.sh status
echo "== $(date +%T) 경로 보고 (1)"
for r in pode2 pode3; do echo "$r: $(timeout 20 ros2 topic info /$r/move_plan 2>&1 | grep -E 'Publisher count|Subscription count|Unknown' | tr '\n' ' ')"; done
for r in pode2 pode3; do echo "$r state: $(timeout 15 ros2 topic echo /$r/state --qos-reliability best_effort --once --timeout 10 2>/dev/null | sed -n 's/^state: *//p' | head -1)"; done
echo "== $(date +%T) bag costmap 구독 줄(로봇 bag 로그)"
for h in pinky@192.168.0.201 pinky@192.168.0.202; do echo "$h: $(ssh -o BatchMode=yes -o ConnectTimeout=5 $h "grep -oE \"Subscribed to topic '[^']*costmap[^']*'\" ~/nav2fleet_real/logs/bag_$TAG.log | sort -u | tr '\n' ' '")"; done
exit $rc
