#!/bin/bash
# WSL 쪽 관제 확인: fleet.launch.py(관제 · pode_fsm · Nav2)를 띄우고 관제가 시킨 첫 이동이 끝나면 <결과 폴더>/stop을 만든 뒤 판정한다.
# 사용: bash fleet_check.sh <Windows IP> <도메인> <결과 폴더(WSL 경로)> [기다릴 s]
#   브리지는 --ns pode1 --arena v7 --start 0.64,0.103,1.5708 로 띄운다(충전 칸 P-3)
# FLEET_WS: 관제가 빌드된 작업 공간의 install (읽기만 한다. 이 가지의 sim · pc · pode와 같은 소스)
# agent_check.sh가 부를 때: JUDGE는 판정 도구, LAUNCH_ARGS는 launch에 더 줄 인자
# set -u 를 쓰지 않는다: /opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽는다
PEER=$1 DOMAIN=$2 OUT=$3 WAIT=${4:-240} JUDGE=${JUDGE:-fleet_check.py}
HERE=$(cd "$(dirname "$0")" && pwd)
RUN=$HOME/isaac_ros2_runs/$(basename "$OUT")_$(date +%H%M%S)  # 관제 기록과 로그는 WSL 디스크에 쓰고 끝나면 옮긴다(/mnt는 느림)
mkdir -p "$OUT" "$RUN"
LINK=$(python3 "$HERE/ros_link.py" "$PEER" "$DOMAIN" "$OUT/fastdds_wsl.xml") || { touch "$OUT/stop"; exit 1; }  # 도메인과 상대를 검사한다
source "${FLEET_WS:-$HOME/gg_build/isaac_escape_052ad4777/src/install}/setup.bash"
eval "$LINK"
export ROS_LOG_DIR=$RUN/ros_log
set -m  # 이게 없으면 bash가 뒤에서 도는 자식의 INT를 막아 launch가 자기 노드를 끝내지 못한다
cd "$RUN"
ros2 launch "$HERE/fleet.launch.py" result_dir:="$RUN" peer:="$PEER" profile:="$OUT/fastdds_wsl.xml" $LAUNCH_ARGS > "$RUN/fleet_launch.txt" 2>&1 &
FLEET=$!
finish() {  # 브리지와 launch를 끝내고 기록을 옮긴다. 판정 전에 해서 끝낼 때 죽은 노드도 fleet.json에 남는다
  trap - EXIT
  touch "$OUT/stop"
  kill -INT $FLEET 2>/dev/null
  wait $FLEET 2>/dev/null
  cp -r "$RUN/." "$OUT/"
}
trap finish EXIT
python3 "$HERE/$JUDGE" --wait "$RUN/fleet_record.jsonl" --seconds "$WAIT"
sleep 1  # 이동이 끝난 뒤의 참 자세까지 남긴다
finish
for _ in $(seq 30); do [ -e "$OUT/bridge.json" ] && break; sleep 1; done
python3 "$HERE/$JUDGE" "$OUT" 2>&1 | tee "$OUT/${JUDGE%.py}.txt"
RC=${PIPESTATUS[0]}
echo "${JUDGE%.py}: $([ "$RC" = 0 ] && echo PASS || echo FAIL)"
exit "$RC"
