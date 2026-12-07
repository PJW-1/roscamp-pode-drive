#!/usr/bin/env bash
# 비전 대역 판단 결과 → pode_fsm obstacle_kind Gazebo 판 한 칸(기준: criteria.md).
# 사용: run_gz.sh <object|person|off|stop>
# 환경 변수:
#   WS_INSTALL  pode_fsm 수신 갈래와 이 갈래가 함께 든 install(기본 /home/ane/ros2camp/eve1207/ws_b2/install)
#   DOMAIN      ROS_DOMAIN_ID(기본 61)
#   RAW_ROOT    원자료 위(기본 /home/ane/gz_runs/eve1207/b2). 칸마다 RAW_ROOT/<칸>/
# 종료 코드: judge.py와 같다(0 통과, 1 불합격, 3 무효). 판정 전에 멈추면 4 메모리, 5 준비 실패, 6 BLOCKED 안 옴, 1 precheck.
set -u
CASE=${1:?"case: object|person|off|stop"}
case $CASE in object|person|off|stop) ;; *) echo "case must be object|person|off|stop" >&2; exit 2;; esac
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
DOMAIN=${DOMAIN:-61}
WS_INSTALL=${WS_INSTALL:-/home/ane/ros2camp/eve1207/ws_b2/install}
RAW_ROOT=${RAW_ROOT:-/home/ane/gz_runs/eve1207/b2}
RAW=$RAW_ROOT/$CASE
LOCK=/home/ane/ros2camp/academy_1207_pm/gz.lock
ROBOT=pode1

# ---- Gazebo는 잠금 안에서만: 잠금을 잡고 이 스크립트를 다시 부른다 ----
if [ -z "${VSD_IN_LOCK:-}" ]; then
  echo "$CASE: waiting for $LOCK $(date '+%F %T')"
  VSD_IN_LOCK=1 exec flock "$LOCK" "$0" "$CASE"
fi

# ---- 환경, 원자료 폴더, 판 로그 ----
set +u  # ROS setup.bash는 정의 안 된 변수를 읽는다
source /opt/ros/jazzy/setup.bash
source /home/ane/ros2camp/eve1207/simenv.sh "$DOMAIN" || exit 1
source "$WS_INSTALL/setup.bash"
set -u
[ -e "$RAW" ] && mv "$RAW" "$RAW.$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RAW"
exec > >(tee -a "$RAW/run.log") 2>&1
echo "== $CASE $(date -Is) domain $ROS_DOMAIN_ID partition $GZ_PARTITION install $WS_INSTALL"
echo "repo $(git -C "$REPO" rev-parse --short HEAD) $(git -C "$REPO" rev-parse --abbrev-ref HEAD)"
/home/ane/ros2camp/eve1207/precheck.sh "$DOMAIN"; rc=$?
[ $rc = 0 ] || { echo "$CASE: precheck rc $rc, stop"; exit 1; }
avail=$(free -m | awk '/Mem:/{print $7}')
[ "$avail" -ge 3000 ] || { echo "$CASE: only $avail MB available, stop"; exit 4; }
nvidia-smi --query-gpu=name,driver_version --format=csv
env | grep -E '^(LIBGL_|GALLIUM_|MESA_|__GLX_)' || echo "(렌더링 환경 변수 없음)"
# 받는 쪽(pode_fsm vision_detections)이 없는 install이면 판이 뜻이 없다
# 실제로 import되는 pode_fsm.node가 WS_INSTALL의 작업 공간 안에 있고 수신 연결이 들어 있어야 한다
if ! python3 -P -c '
import importlib.util, os, sys
ws = os.path.dirname(os.path.abspath(sys.argv[1]))
spec = importlib.util.find_spec("pode_fsm.node")
src = os.path.abspath(spec.origin) if spec and spec.origin else ""
ok = src.startswith(ws + os.sep) and "vision_detections" in open(src, encoding="utf-8").read()
print("pode_fsm.node:", src)
sys.exit(0 if ok else 1)
' "$WS_INSTALL"; then
  echo "$CASE: pode_fsm in $WS_INSTALL has no vision_detections, stop"; exit 5
fi

# ---- 내가 띄운 것만 정리 ----
PIDS=()
LAUNCH=""
mine() { grep -qx "$1" <<< "$(jobs -p)"; }  # 아직 살아 있는 내 자식인가
sig() { mine "$2" && kill "-$1" "$2" 2>/dev/null; }
cleanup() {
  # 내 자식만: jobs -p에 아직 있는 PID에만 신호를 보낸다(끝난 PID 재사용 방지)
  # 비대화형 셸의 & 자식은 SIGINT를 무시하므로 TERM으로 끝낸다(ros2 bag record는 TERM에서 닫는다)
  for p in "${PIDS[@]}"; do sig TERM "$p"; done
  sleep 3
  for p in "${PIDS[@]}"; do sig KILL "$p"; done
  PIDS=()
  if [ -n "$LAUNCH" ] && mine "$LAUNCH"; then
    kill -INT -- "-$LAUNCH" 2>/dev/null
    for _ in $(seq 30); do mine "$LAUNCH" || break; sleep 1; done
    mine "$LAUNCH" && kill -KILL -- "-$LAUNCH" 2>/dev/null
  fi
  LAUNCH=""
}
trap cleanup EXIT

# ---- 1. Gazebo 한 대: d2, 고정 경로 충돌 검사 켬, pode_fsm 판단 결과 받기 켬 ----
ARGS="layout:=d2 start:=P-1 gui:=false rviz:=false fixed_line_collision_check:=true fsm_vision_detections:=true"
[ "$CASE" != person ] && ARGS="$ARGS obstacles:=d2_express_box"
echo "launch: ros2 launch fleet_gz_sim one_pode.launch.py $ARGS"
( cd "$RAW" && exec setsid ros2 launch fleet_gz_sim one_pode.launch.py $ARGS > "$RAW/launch.out" 2>&1 ) &
LAUNCH=$!
python3 "$HERE/judge.py" wait --robot $ROBOT --until idle --count 3 --timeout 240 \
  || { echo "$CASE: $ROBOT not IDLE, stop (see launch.out)"; exit 5; }

# ---- 2. 녹화, 비전 대역, (사람 칸) 사람 대역, 주행 ----
ros2 bag record -o "$RAW/bag" /$ROBOT/state /$ROBOT/vision/detections /$ROBOT/sim/truth \
  /sim/obstacle_markers /sim/person_markers > "$RAW/bag.out" 2>&1 &
BAG=$!; PIDS+=("$BAG")
DETECT=true; [ "$CASE" = off ] && DETECT=false
"$(ros2 pkg prefix pode_avoidance)/lib/pode_avoidance/vision_stand_in" --ros-args -r __ns:=/$ROBOT \
  -p use_sim_time:=true -p publish_detections:=$DETECT > "$RAW/stand_in.out" 2>&1 &
STANDIN=$!; PIDS+=("$STANDIN")
echo "stand-in pid $STANDIN publish_detections:=$DETECT"
WAITBOX="--wait-box 120"
if [ "$CASE" = person ]; then
  WAITBOX=""
  python3 "$HERE/person_stand_in.py" > "$RAW/person.out" 2>&1 &
  PERSON=$!; PIDS+=("$PERSON")
  sleep 5
  mine "$PERSON" || { echo "$CASE: person stand-in died"; cat "$RAW/person.out"; exit 5; }
  cat "$RAW/person.out"
fi
sleep 2
"$(ros2 pkg prefix fleet_gz_sim)/lib/fleet_gz_sim/drive_check" --robot $ROBOT --layout d2 --plan stage2 \
  --laps 1 --timeout 180 $WAITBOX --json "$RAW/drive.json" > "$RAW/drive.out" 2>&1 &
DRIVE=$!; PIDS+=("$DRIVE")
echo "drive_check pid $DRIVE: stage2 (N_W > X_W > X_E > N_E crosses the express middle)"

# ---- 3. BLOCKED(막은 점 있음) 30번 연속(6 s)을 기다린다 ----
if ! python3 "$HERE/judge.py" wait --robot $ROBOT --until blocked --count 30 --timeout 420; then
  echo "$CASE: no BLOCKED, stop (see drive.out)"; tail -3 "$RAW/drive.out"; exit 6
fi

# ---- 4. (stop 칸) 비전 대역을 끝낸다. 그 뒤 6 s 더 녹화 ----
KILL_ARG=""
if [ "$CASE" = stop ]; then
  T=$(date +%s.%N); sig KILL "$STANDIN"; echo "$T" > "$RAW/kill_t.txt"
  echo "stand-in $STANDIN killed at $T"
  KILL_ARG="--kill-t $RAW/kill_t.txt"
fi
sleep 6

# ---- 5. 정리 뒤 판정 ----
sig TERM "$DRIVE"
[ "$CASE" = person ] && { sig TERM "$PERSON"; for _ in $(seq 10); do mine "$PERSON" || break; sleep 1; done; }
sig TERM "$BAG"; for _ in $(seq 15); do mine "$BAG" || break; sleep 1; done
cleanup
python3 "$HERE/judge.py" judge --bag "$RAW/bag" --case "$CASE" --robot $ROBOT $KILL_ARG \
  --out "$RAW/verdict.json"
