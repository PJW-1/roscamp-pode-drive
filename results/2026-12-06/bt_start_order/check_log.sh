#!/usr/bin/env bash
# launch 기록에서 Nav2 bringup 실패 표지를 센다(G12 켜는 순서 확인용).
# 사용: check_log.sh [--expect N] LOG...
#   --expect N: 주행 쪽 lifecycle manager의 "Managed nodes are active"가 N대(namespace 수)
#               이상이어야 통과. 이 줄은 INFO라 nav_log_level:=info(또는 log_level:=info)일 때만 찍힌다.
# 실패 표지가 하나라도 있거나 --expect를 못 채우면 1로 끝난다. 뒤의 두 표지는 gz.launch.py의
# wait_ready(기본 180초 안에 세 대가 IDLE이 아니면 launch 전체를 끝낸다)가 찍는다.
expect=0
if [ "$1" = "--expect" ]; then expect=$2; shift 2; fi
[ $# -gt 0 ] || { echo "usage: $0 [--expect N] LOG..." >&2; exit 2; }
markers=(
  "Error loading XML"
  "action server not available after waiting"
  "Failed to change state for node: bt_navigator"
  "Failed to bring up all requested nodes"
  "robots not IDLE after"
  "로봇이 IDLE이 되지 않아 끝낸다"
)
bad=0
for log in "$@"; do
  echo "== $log"
  for m in "${markers[@]}"; do
    n=$(grep -a -c -- "$m" "$log")
    echo "  $n  $m"
    [ "$n" -gt 0 ] && bad=1
  done
  # 주행 쪽이 켜진 로봇(namespace)들. 색 코드는 지운다
  active=$(sed 's/\x1b\[[0-9;]*m//g' "$log" \
    | grep -a -o '\[[A-Za-z0-9_]*\.\?lifecycle_manager_navigation\]: Managed nodes are active' \
    | sed 's/\.\?lifecycle_manager_navigation.*//; s/^\[//' | sort -u | tr '\n' ' ')
  count=$(echo "$active" | wc -w)
  echo "  navigation active: $count ($active)"
  if [ "$expect" -gt 0 ] && [ "$count" -lt "$expect" ]; then bad=1; fi
done
if [ $bad -eq 0 ]; then echo "PASS"; else echo "FAIL"; fi
exit $bad
