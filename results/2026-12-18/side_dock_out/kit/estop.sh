#!/usr/bin/env bash
# 이 PC에서 팀 비상정지 노드를 켠다(팀원 노드가 없을 때만). estop.sh | estop.sh release | estop.sh stop(로봇 정지)
source "$(dirname "$(readlink -f "$0")")/env.sh"; it_net || exit 1; cd "$IT" || exit 1
case ${1:-} in
  stop) exec curl -s -X POST http://127.0.0.1:8100/estop -H 'Content-Type: application/json' -d '{"source":"ADMIN"}' ;;
  release) export ROS_SUPER_CLIENT=TRUE; exec python3 estop_release.py ;;
  '') exec ros2 run estop estop_node --ros-args -p state_file:="$IT/runs/estop_state.json" -p http_host:=127.0.0.1 ;;
  *) sed -n 2p "$0"; exit 2 ;;
esac
