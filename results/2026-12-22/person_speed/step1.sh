#!/usr/bin/env bash
# 사람 속도 실물 1단계(로봇 한 대, 세워 둔 채). 주행 명령은 보내지 않는다. 끝나면 여기서 띄운 것만 끈다
#   step1.sh [pode1|pode2]   기본 pode1
# 주소 · 묶음 폴더는 12-17 hosts.conf와 같다. pode1 홈의 ~/nav2fleet_real은 다른 사람 것이라 ~/ifp_1216을 홈으로 삼는다. pode2는 홈이 우리 것이다
R=${1:-pode1} PC=192.168.2.252
case $R in
  pode1) ROBOT=pinky@192.168.2.200 PORT=4000 DIR=/ifp_1216 ;;
  pode2) ROBOT=pinky@192.168.2.201 PORT=4001 DIR= ;;
  *) echo "로봇은 pode1 또는 pode2: $R"; exit 2 ;;
esac
WS=$HOME/person_check SRC=$HOME/person_check/src/roscamp-pode-drive LOG=$HOME/person_check/log_step1_$R
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH VIRTUAL_ENV FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export PATH=/usr/local/bin:/usr/bin:/bin PYTHONUNBUFFERED=1
mkdir -p "$LOG" "$WS/src"; exec > >(tee "$LOG/all.txt") 2>&1
bad() { echo "멈춤: $*"; exit 1; }
on_robot() { ssh -n -o BatchMode=yes -o ConnectTimeout=5 "$ROBOT" "export HOME=\"\$HOME$DIR\"; $*"; }
sees() { [ "$(ROS_SUPER_CLIENT=TRUE ros2 topic info --no-daemon --spin-time 5 "/$R/$1" 2> /dev/null | sed -n 's/^Publisher count: //p')" -gt 0 ] 2> /dev/null; }
ds= base= cam= vis=
finish() {
  trap - EXIT; trap '' INT TERM
  [ -n "$vis" ] && { kill -TERM "$vis"; wait "$vis"; } 2> /dev/null
  [ -n "$cam" ] && on_robot "pkill -TERM -f '[g]st-launch-1.0 .*host=$PC port=$PORT '"
  [ -n "$base" ] && on_robot 'p=$(cat ~/nav2fleet_real/logs/person_check.pid) && kill -TERM -- "-$p"'
  [ -n "$ds" ] && kill -TERM -- "-$ds" 2> /dev/null
  echo "여기서 띄운 것을 껐다. 전체 기록: $LOG/all.txt"
}
trap finish EXIT; trap 'exit 130' INT TERM

echo "== 1. 코드와 빌드"
[ -x "$HOME/vision_venv/bin/python3" ] || bad "YOLO 파이썬이 없다: ~/vision_venv/bin/python3"
if [ ! -d "$SRC/.git" ]; then
  git clone -q --depth 1 --filter=blob:none --sparse -b integ/real-1218 https://github.com/PJW-1/roscamp-pode-drive.git "$SRC" &&
    git -C "$SRC" sparse-checkout set pode config tools interfaces || bad "코드를 못 받음"
else
  git -C "$SRC" fetch -q --depth 1 origin integ/real-1218 && git -C "$SRC" checkout -q --detach FETCH_HEAD || bad "새 코드를 못 받음"
fi
source /opt/ros/jazzy/setup.bash
( cd "$WS" && colcon build --packages-up-to pode_vision ) || bad "빌드 실패"
source "$WS/install/setup.bash"
echo "커밋 $(git -C "$SRC" log --oneline -1)"

echo "== 2. 통신"
ip -4 addr | grep -q " $PC/" || bad "이 PC의 주소가 $PC 가 아니다(관제 PC에서 한다)"
on_robot true || bad "$ROBOT 에 ssh가 안 된다"
on_robot '[ -f ~/nav2fleet_real/bringup_only.launch.py ]' || bad "$R 에 우리 묶음(~$DIR/nav2fleet_real)이 없다"
DS=$(ss -ulnH | grep -oE ':1181[12] ' | tr -d ': ' | sort -u)
case $DS in
  11811|11812) ;;
  '') DS=11811; setsid bash "$SRC/tools/real_pode/discovery_server.sh" > "$LOG/server.txt" 2>&1 < /dev/null & ds=$!; sleep 2; echo "디스커버리 서버를 켰다" ;;
  *) bad "서버 11811과 11812가 함께 떠 있다. 하나만 남긴다" ;;
esac
export DISCOVERY_SERVER=$PC:${DS:=11811}
source "$SRC/tools/real_pode/net.sh"
t0=$(date +%s%N); tr=$(on_robot 'date +%s%N'); t1=$(date +%s%N)
echo "도메인 $ROS_DOMAIN_ID, 서버 $ROS_DISCOVERY_SERVER, 로봇 시계 - PC 시계 = $(( (tr - (t0 + t1) / 2) / 1000000 )) ms(재는 오차 $(( (t1 - t0) / 2000000 )) ms)"

echo "== 3. 로봇(라이다 · 바퀴 위치)과 카메라"
sees vision/detections && bad "$R 검출 노드가 이미 떠 있다. 관제(fleet.sh)를 내리고 다시 한다"
if sees scan; then echo "로봇이 이미 켜져 있다(그대로 쓴다)"
else
  on_robot "cd ~/nav2fleet_real && mkdir -p logs && export DISCOVERY_SERVER=$DISCOVERY_SERVER && source ./env.sh && { setsid ros2 launch ./bringup_only.launch.py namespace:=$R > logs/person_check.log 2>&1 < /dev/null & echo \$! > logs/person_check.pid; }" || bad "로봇을 못 켰다"
  base=1; sleep 12
  sees scan || { on_robot 'tail -15 ~/nav2fleet_real/logs/person_check.log'; bad "라이다가 안 나온다"; }
  echo "로봇의 기본 노드만 켰다(주행 노드 없음)"
fi
on_robot "pgrep -f '[g]st-launch-1.0 .*host=$PC port=$PORT '" > /dev/null
case $? in
  0) echo "카메라 송출이 이미 켜져 있다(그대로 쓴다)" ;;
  1) ssh -o BatchMode=yes "$ROBOT" "bash -s -- $PC $PORT" < "$SRC/pode/pode_vision/scripts/camera_tx.sh" > "$LOG/camera.txt" 2>&1 & cam=1 ;;
  *) bad "$ROBOT 에 ssh가 안 된다" ;;
esac

echo "== 4. 검출 + 속도 계산(실물 판과 같은 vision.sh)"
bash "$SRC/tools/real_pode/transport_cleaner/vision.sh" run $R > "$LOG/vision.txt" 2>&1 < /dev/null & vis=$!
for _ in $(seq 90); do grep -qE "YOLO model=|has died" "$LOG/vision.txt" && break; kill -0 "$vis" 2> /dev/null || break; sleep 1; done
grep -q "YOLO model=" "$LOG/vision.txt" || { tail -20 "$LOG/vision.txt"; bad "검출 노드가 안 떴다"; }
sleep 5
check() { python3 "$SRC/pode/pode_vision/scripts/track_check.py" $R "$1" "$LOG/$2.jsonl"; }

echo; echo "== 5. 아무도 없을 때(5 s). 로봇 앞 1 m를 비운다"; read -rp "준비되면 Enter: "; check 5 empty
echo; echo "== 6. 서 있는 사람(12 s). 로봇 정면 약 0.7 m에 가만히 선다"; read -rp "섰으면 Enter: "; check 12 stand
echo; echo "== 7. 지나가는 사람(20 s). 정면 약 0.7 m 앞을 천천히 왼쪽에서 오른쪽으로, 3초 쉬고 오른쪽에서 왼쪽으로 지나간다"
read -rp "시야 밖(로봇에서 볼 때 왼쪽)에 있으면 Enter, '시작'이 나오면 걷는다: "; check 20 walk

echo; echo "== 8. 노드 기록"
grep -hE "tracks: frames|frames had no|YOLO [0-9.]+ fps|has died|Traceback" "$LOG/vision.txt" | tail -8
