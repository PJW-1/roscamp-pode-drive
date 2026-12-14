#!/usr/bin/env bash
# 식힘 기록(읽기만): 1분마다 세 대 온도 · 스로틀 · 부하 평균 · ROS 프로세스 수
for i in $(seq 1 45); do
  line="$(date +%T)"
  for h in pinky@192.168.0.200 pinky@192.168.0.201 pinky@192.168.0.202; do
    r=$(timeout 8 ssh -o ConnectTimeout=4 $h 'echo "$(vcgencmd measure_temp | cut -d= -f2) $(vcgencmd get_throttled | cut -d= -f2) load $(cut -d" " -f1-3 /proc/loadavg) ros $(pgrep -c -f "ros2|nav2|pode_fsm|component_container" )"' 2>/dev/null)
    line="$line | ${h##*.} ${r:-응답없음}"
  done
  echo "$line"
  sleep 60
done
