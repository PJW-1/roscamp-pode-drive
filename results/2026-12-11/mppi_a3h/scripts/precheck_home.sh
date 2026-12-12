#!/usr/bin/env bash
# v2_chain.sh의 칸 앞 확인(집 PC, run_a3h.sh가 PRECHECK로 넘긴다): 이 도메인에 다른 ROS 노드가 없어야 칸을 시작한다.
#   precheck_home.sh DOMAIN   # 0 = 비었음, 1 = 노드가 있음(남의 판 · 실물 토픽)
dom=${1:?usage: precheck_home.sh DOMAIN}
if ! nodes=$(ROS_DOMAIN_ID=$dom timeout 30 ros2 node list --no-daemon 2>/dev/null); then
  echo "domain $dom: ros2 node list failed or timed out"; exit 1  # 확인 못 하면 빈 도메인으로 치지 않는다
fi
if [ -n "$nodes" ]; then
  echo "domain $dom has nodes:"; echo "$nodes"; exit 1
fi
echo "domain $dom empty"
