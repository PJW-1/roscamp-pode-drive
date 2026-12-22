#!/bin/bash
# Git Bash에서 돈다: WSL 쪽 drive_check.sh와 Isaac 쪽 robot_bridge.py를 같이 띄운다. 종료 코드 0이면 합격.
# 사용(GPU 잠금 아래에서): bash <C 드라이브의 gpu_run.sh> "isaac-ros2 bridge" bash learning/isaac_ros2/run_drive_check.sh D:/isaac/runs/isaac_ros2/<새 이름> [robot_bridge.py 인자]
# CHECK=nav_check.sh를 주면 WSL 쪽에서 주행 확인 대신 Nav2 확인을 돌린다(--ns pode1과 함께)
OUT=$1
shift
HERE=$(cd "$(dirname "$0")" && pwd -W)
wsl_path() { local p=${1//\\//}; echo "/mnt/$(echo "${p:0:1}" | tr '[:upper:]' '[:lower:]')${p:2}"; }
[[ $OUT == [A-Za-z]:/* ]] || { echo "give a Windows path like D:/..."; exit 1; }
[ -e "$OUT" ] && { echo "$OUT exists; use a new name"; exit 1; }
mkdir -p "$OUT"
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES
export WSLENV="$WSLENV:AGENT:AGENT_ENV_DIR:FAULT"  # agent_check.sh가 읽는 것
WSL_IP=$(wsl -e hostname -I | awk '{print $1}')
WIN_IP=$(wsl -e ip route show default | awk '{print $3; exit}')
echo "WSL $WSL_IP, Windows $WIN_IP"
MSYS_NO_PATHCONV=1 wsl -e bash "$(wsl_path "$HERE")/${CHECK:-drive_check.sh}" "$WIN_IP" 88 "$(wsl_path "$OUT")" 240 > "$OUT/wsl.log" 2>&1 &
CHECK=$!
"${ISAAC_PY:-D:/isaac/IsaacLab/.venv/Scripts/python.exe}" "$HERE/robot_bridge.py" --peer "$WSL_IP" --out "$OUT" --seconds 400 "$@" > "$OUT/isaac.log" 2>&1
BRIDGE=$?
wait $CHECK
RC=$?
grep "^\[robot_bridge\]" "$OUT/isaac.log"
tail -1 "$OUT/wsl.log"
[ $BRIDGE = 0 ] && [ $RC = 0 ]
