#!/usr/bin/env bash
# 연결 확인(읽기만): 서버, 보이는 노드, central · 브리지 · 팔 · 비상정지 상태
source "$(dirname "$(readlink -f "$0")")/env.sh"
it_net || exit 1; export ROS_SUPER_CLIENT=TRUE
ss -uln | grep -q ':11811\b' && echo "서버 11811 듣는 중" || echo "서버 없음"
echo "-- 노드"; ros2 node list --no-daemon --spin-time 8
one() { echo "-- $1"; timeout 12 ros2 topic echo --once --no-daemon --spin-time 5 "$@" 2>&1 | head -12; }
one /central/state; one /system/mode --qos-durability transient_local --qos-reliability reliable
echo "-- /safety/estop"; python3 "$IT/estop_check.py"
for a in arm_left arm_right arm_ship; do one /$a/state --qos-reliability best_effort; done
