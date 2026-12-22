#!/bin/bash
# WSL 쪽 관제 확인: fleet.launch.py(관제 · pode_fsm · Nav2)를 띄우고 관제가 시킨 첫 이동이 끝나면 <결과 폴더>/stop을 만든 뒤 판정한다.
# 사용: bash fleet_check.sh <Windows IP> <도메인> <결과 폴더(WSL 경로)> [기다릴 s]
#   브리지는 --ns pode1 --arena v7 --start 0.64,0.103,1.5708 로 띄운다(충전 칸 P-3)
# FLEET_WS: 관제가 빌드된 작업 공간의 install (읽기만 한다. 이 가지의 sim · pc · pode와 같은 소스)
# set -u 를 쓰지 않는다: /opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽는다
PEER=$1 DOMAIN=$2 OUT=$3 WAIT=${4:-240}
HERE=$(cd "$(dirname "$0")" && pwd)
RUN=$HOME/isaac_ros2_runs/$(basename "$OUT")_$(date +%H%M%S)  # 관제 기록과 로그는 WSL 디스크에 쓰고 끝나면 옮긴다(/mnt는 느림)
mkdir -p "$OUT" "$RUN"
python3 "$HERE/ros_link.py" "$PEER" "$OUT/fastdds_wsl.xml"
source "${FLEET_WS:-$HOME/gg_build/isaac_escape_052ad4777/src/install}/setup.bash"
export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_LOG_DIR=$RUN/ros_log
export FASTRTPS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml FASTDDS_DEFAULT_PROFILES_FILE=$OUT/fastdds_wsl.xml
set -m  # 이게 없으면 bash가 뒤에서 도는 자식의 INT를 막아 launch가 자기 노드를 끝내지 못한다
cd "$RUN"
ros2 launch "$HERE/fleet.launch.py" result_dir:="$RUN" > "$RUN/fleet_launch.txt" 2>&1 &
FLEET=$!
trap 'touch "$OUT/stop"; kill -INT $FLEET 2>/dev/null; wait $FLEET 2>/dev/null; cp -r "$RUN/." "$OUT/"' EXIT
python3 "$HERE/fleet_check.py" --wait "$RUN/fleet_record.jsonl" --seconds "$WAIT"
sleep 1
touch "$OUT/stop"
cp "$RUN/fleet_record.jsonl" "$OUT/"
for _ in $(seq 30); do [ -e "$OUT/bridge.json" ] && break; sleep 1; done
python3 "$HERE/fleet_check.py" "$OUT" 2>&1 | tee "$OUT/fleet_check.txt"
RC=${PIPESTATUS[0]}
trap - EXIT
kill -INT $FLEET 2>/dev/null
wait $FLEET 2>/dev/null
cp -r "$RUN/." "$OUT/"
echo "fleet_check: $([ "$RC" = 0 ] && echo PASS || echo FAIL)"
exit "$RC"
