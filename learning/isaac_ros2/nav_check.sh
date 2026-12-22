#!/bin/bash
# WSL 쪽 Nav2 확인: pode_nav_config의 nav2.launch.py를 임시 경기장 지도로 띄우고 nav_check.py가 목표 하나를 보낸다. 끝나면 <결과 폴더>/stop을 만든다.
# 사용: bash nav_check.sh <Windows IP> <도메인> <결과 폴더(WSL 경로)> [기다릴 s]    브리지는 --ns pode1로 띄운다
# NAV_WS: pode_nav_config가 빌드된 작업 공간의 install (기본 ~/kd1214_ws/install, 읽기만 한다)
# set -u 를 쓰지 않는다: /opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽는다
PEER=$1 DOMAIN=$2 OUT=$3 WAIT=${4:-240}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
python3 "$HERE/ros_link.py" "$PEER" "$OUT/fastdds_wsl.xml"
python3 "$HERE/nav_check.py" --write-map "$OUT"
source "${NAV_WS:-$HOME/kd1214_ws/install}/setup.bash"
export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_LOG_DIR=$OUT/ros_log
export FASTRTPS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml FASTDDS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml
set -m  # 이게 없으면 bash가 뒤에서 도는 자식의 INT를 막아 launch가 자기 노드를 끝내지 못한다
# robot_bridge.py의 기본 시작 자리(0.40, 0.49, 0)를 AMCL 시작 자세로 준다
ros2 launch pode_nav_config nav2.launch.py namespace:=pode1 use_sim_time:=true map:="$OUT/map.yaml" \
  initial_x:=0.40 initial_y:=0.49 initial_yaw:=0.0 > "$OUT/nav2.txt" 2>&1 &
NAV=$!
trap 'touch "$OUT/stop"; kill -INT $NAV 2>/dev/null; wait $NAV 2>/dev/null' EXIT
python3 "$HERE/nav_check.py" --out "$OUT" --wait "$WAIT" 2>&1 | tee "$OUT/nav_check.txt"
RC=${PIPESTATUS[0]}
echo "nav_check: $([ "$RC" = 0 ] && echo PASS || echo FAIL)"
exit "$RC"
