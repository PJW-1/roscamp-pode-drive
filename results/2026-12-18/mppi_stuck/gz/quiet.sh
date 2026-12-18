#!/usr/bin/env bash
# WSL이 조용한지: 1분 부하 평균과 다른 시험 · 빌드 · Gazebo 프로세스 수(두 판 더, 사용자 결정 12-18)
read -r load1 _ < /proc/loadavg
n=$(pgrep -fc '[t]7\.sh|[t]est_robots\.sh|[p]ytest|[c]olcon|[g]z sim')
echo "$load1 $n"
