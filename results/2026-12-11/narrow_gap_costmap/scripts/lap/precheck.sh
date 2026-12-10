#!/usr/bin/env bash
# 집 PC 판 전 확인: precheck.sh <도메인>. 그 도메인(localhost)에 다른 노드의 토픽이 없어야 한다(12-08 gz1.sh와 같은 확인).
# 끝 코드: 0 비어 있음, 5 다른 토픽이 있음, 6 토픽 목록을 못 얻음(시간 초과 포함), 2 사용법.
[ -n "${1:-}" ] || { echo "usage: precheck.sh <domain>"; exit 2; }
# shellcheck disable=SC1091
source "${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}"
export ROS_DOMAIN_ID=$1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "precheck domain $1 $(date -Is)"
topics=$(timeout 30 ros2 topic list --no-daemon --spin-time 3 2>&1); rc=$?
echo "$topics"
[ "$rc" = 0 ] || { echo "precheck: ros2 topic list failed rc=$rc"; exit 6; }
extra=$(echo "$topics" | grep '^/' | grep -vx '/parameter_events' | grep -vx '/rosout')
[ -z "$extra" ] || { echo "precheck: domain $1 not empty: $(echo "$extra" | tr '\n' ' ')"; exit 5; }
echo "precheck: domain $1 empty"
