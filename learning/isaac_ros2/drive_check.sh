#!/bin/bash
# WSL 쪽 주행 확인: 환경을 넣고 주제를 bag으로 녹화하며 drive_check.py를 돌린다. 끝나면 <결과 폴더>/stop을 만들어 robot_bridge.py를 끝낸다.
# 사용: bash drive_check.sh <Windows IP(ip route의 default via)> <도메인> <결과 폴더(WSL 경로, 브리지와 같은 폴더)> [기다릴 s, 기본 300] [로봇 이름]
# set -u 를 쓰지 않는다: /opt/ros/jazzy/setup.bash가 정의 안 된 변수를 읽는다
PEER=$1 DOMAIN=$2 OUT=$3 WAIT=${4:-300} NS=$5
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
[ -e "$OUT/bag" ] && { echo "$OUT/bag exists; use a new folder"; exit 1; }
LINK=$(python3 "$HERE/ros_link.py" "$PEER" "$DOMAIN" "$OUT/fastdds_wsl.xml") || { touch "$OUT/stop"; exit 1; }  # 도메인과 상대를 검사한다
source /opt/ros/jazzy/setup.bash
eval "$LINK"
P=${NS:+/$NS}
set -m  # 이게 없으면 bash가 뒤에서 도는 자식의 INT를 막아 bag이 제대로 닫히지 않는다
ros2 bag record -o "$OUT/bag" /clock "$P/odom" "$P/sim/truth" "$P/tf" "$P/tf_static" "$P/joint_states" "$P/scan" "$P/cmd_vel" \
  > "$OUT/bag.txt" 2>&1 &
BAG=$!
trap 'touch "$OUT/stop"; kill -INT $BAG 2>/dev/null; wait $BAG 2>/dev/null' EXIT
python3 "$HERE/drive_check.py" --out "$OUT" --wait "$WAIT" ${NS:+--ns "$NS"} 2>&1 | tee "$OUT/drive_check.txt"
RC=${PIPESTATUS[0]}
echo "drive_check: $([ "$RC" = 0 ] && echo PASS || echo FAIL)"
exit "$RC"
