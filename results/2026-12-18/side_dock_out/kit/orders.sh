#!/usr/bin/env bash
# 가짜 central과 브리지 대역을 켠다: 켜고 20초 뒤부터 가짜 주문 4건이 들어가 로봇이 움직인다. Ctrl+C로 끝낸다
# 관제를 FAKE_ORDER=1로 켠 뒤에만 쓴다(진짜 central · 브리지와 같이 켜지 않는다)
source "$(dirname "$(readlink -f "$0")")/env.sh"; it_net || exit 1; cd "$IT" || exit 1
pgrep -f 'fake_arms:=arm_left.*fake_central:=false|fake_central:=false.*fake_arms:=arm_left' > /dev/null || { echo "관제가 FAKE_ORDER=1로 떠 있지 않다"; exit 1; }
pgrep -f "iponic_bringup pc.launch.*map_file:=[^ ]*_p3.yaml" > /dev/null && on=pode3 || on=
[ "$on" = "${SOLO:-}" ] || { echo "관제와 주문의 SOLO가 다르다(관제: ${on:-세 대})"; exit 1; }
for t in /central/orders /central/state; do
  out=$(timeout 15 env ROS_SUPER_CLIENT=TRUE ros2 topic info --no-daemon --spin-time 4 $t 2>&1)
  case $out in *"Publisher count: 0"*|*"nknown topic"*) ;; *) echo "진짜 central이 떠 있거나 확인하지 못함($t): $out"; exit 1 ;; esac
done
[ "${OUT_SIDE:-0}" = 1 ] && { MAP_FILE=$IT/fleet_map_v7_oside.yaml; export PYTHONPATH=$IT/overlay_oside/py:$PYTHONPATH; }
sc=$(ros2 pkg prefix fake_robots)/share/fake_robots/scenarios/real_three_orders.yaml
[ -z "${SOLO:-}" ] || { sc=$IT/orders_p3.yaml; MAP_FILE=$IT/fleet_map_v7_oside_p3.yaml; }
python3 -m service_bridge.tools.board_trips_stub & b=$!
ros2 run fake_robots fake_central_node --ros-args -r __node:=fake_central -p scenario_file:="$sc" -p map_file:="${MAP_FILE:-v7}" & c=$!
trap 'kill -INT $b $c 2> /dev/null' INT TERM HUP EXIT; echo "가짜 주문 시작 $(date +%T)"; wait
